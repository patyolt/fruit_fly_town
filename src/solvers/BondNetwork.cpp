// Mortar bonds: bonded boxes move as rigid clusters; bonds break under impacts and under loads
// that have no compressive path to a support. docs/RIGID_BODY.md, section 10.
#include "fft/solvers/BondNetwork.hpp"
#include "fft/solvers/BoxContact.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <queue>
#include <limits>
namespace fft {
namespace {
constexpr double kJoint = .006;      // m: each box is grown by this to find bonds (mortar joints up to 12 mm)
constexpr int kFaceContact = 3;      // contact points of a shared face (an edge or corner gives fewer)
constexpr double kAlong = .5;        // cos 60 degrees: a bond "below", "ahead", ... within 60 degrees
constexpr double kCrush = 20;        // an impulse this many times the bonds' hold breaks even in compression
constexpr int kLoadCheckSteps = 12;  // the load check runs this often while nothing breaks
constexpr double kCell = 1;          // m: grid cell of a cluster's parts (broad phase)
}  // namespace

void BondNetwork::findBonds(const Scene& s) {
  const int n = int(s.bodies.size());
  bondsOf.assign(n, {});
  std::vector<int> order;
  std::vector<Vec3> lo(n), hi(n);
  for (int i = 0; i < n; ++i) {
    const Body& b = s.bodies[i];
    if (b.bond_group.empty() || b.shape != "box" || b.removed || b.soft) continue;
    b.bounds(lo[i], hi[i]);
    lo[i].array() -= kJoint, hi[i].array() += kJoint;
    order.push_back(i);
  }
  std::sort(order.begin(), order.end(), [&](int i, int k) { return lo[i].x() < lo[k].x(); });
  auto grown = [](Body b) { b.size.array() += 2 * kJoint; return b; };
  for (size_t p = 0; p < order.size(); ++p)
    for (size_t q = p + 1; q < order.size() && lo[order[q]].x() <= hi[order[p]].x(); ++q) {
      int i = std::min(order[p], order[q]), k = std::max(order[p], order[q]);
      const Body &a = s.bodies[i], &b = s.bodies[k];
      if (a.bond_group != b.bond_group || (a.fixed && b.fixed)) continue;
      if (lo[i].y() > hi[k].y() || lo[k].y() > hi[i].y() || lo[i].z() > hi[k].z() || lo[k].z() > hi[i].z()) continue;
      std::vector<ContactPoint> touch = boxBoxContacts(grown(a), grown(b));
      if (int(touch.size()) < kFaceContact) continue;
      bondsOf[i].push_back(int(bonds.size())), bondsOf[k].push_back(int(bonds.size()));
      bonds.push_back({i, k, a.rotation.conjugate() * touch[0].normal});
    }
}

Vec3 BondNetwork::worldNormal(const Scene& s, const Bond& bond, int from) const {
  Vec3 n = s.bodies[bond.a].rotation * bond.normal;
  return from == bond.a ? n : Vec3(-n);
}

int BondNetwork::intactBonds() const {
  return int(std::count_if(bonds.begin(), bonds.end(), [](const Bond& b) { return b.intact; }));
}

// Connected parts (intact bonds) become clusters. Each proxy carries the parts' total mass,
// momentum and angular momentum, so splitting a moving cluster keeps its motion.
void BondNetwork::buildClusters(Scene& s) {
  const int n = int(s.bodies.size());
  std::vector<int> parent(n);
  for (int i = 0; i < n; ++i) parent[i] = i;
  auto root = [&](int i) {
    while (parent[i] != i) i = parent[i] = parent[parent[i]];
    return i;
  };
  for (const Bond& b : bonds)
    if (b.intact) parent[root(b.a)] = root(b.b);
  std::vector<int> label(n, -1), size(n, 0);
  for (int i = 0; i < n; ++i) ++size[root(i)];
  clusters.clear();
  cluster.assign(n, -1);
  for (int i = 0; i < n; ++i) {
    int r = root(i);
    if (size[r] < 2) continue;
    if (label[r] < 0) label[r] = int(clusters.size()), clusters.emplace_back();
    cluster[i] = label[r];
    clusters[label[r]].members.push_back(i);
  }
  for (size_t c = 0; c < clusters.size(); ++c) {
    Cluster& k = clusters[c];
    double mass = 0;
    Vec3 centre = Vec3::Zero(), momentum = Vec3::Zero();
    bool fixed = false;
    for (int i : k.members) {
      const Body& b = s.bodies[i];
      mass += b.mass, centre += b.mass * b.position, momentum += b.mass * b.velocity;
      fixed |= b.fixed;
    }
    centre /= mass;
    Eigen::Matrix3d inertia = Eigen::Matrix3d::Zero();
    Vec3 spin = Vec3::Zero();  // angular momentum about the centre of mass
    for (int i : k.members) {
      const Body& b = s.bodies[i];
      Eigen::Matrix3d R = b.rotation.toRotationMatrix(), own = R * b.localInertia().asDiagonal() * R.transpose();
      Vec3 r = b.position - centre;
      inertia += own + b.mass * (r.squaredNorm() * Eigen::Matrix3d::Identity() - r * r.transpose());
      spin += own * b.angular_velocity + b.mass * r.cross(b.velocity - momentum / mass);
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> principal(inertia);
    Eigen::Matrix3d Q = principal.eigenvectors();
    if (Q.determinant() < 0) Q.col(2) *= -1;
    Vec3 I = principal.eigenvalues();
    Body& p = k.proxy;
    p = Body();
    p.id = "cluster " + std::to_string(c);
    p.shape = "box";
    p.mass = mass;
    p.fixed = fixed;
    // The box with these principal moments: I_x = m (y^2 + z^2) / 12, ...
    for (int a = 0; a < 3; ++a)
      p.size[a] = std::sqrt(std::max(6 / mass * (I[(a + 1) % 3] + I[(a + 2) % 3] - I[a]), 1e-12));
    p.position = centre;
    p.rotation = Eigen::Quaterniond(Q).normalized();
    p.velocity = fixed ? Vec3::Zero() : Vec3(momentum / mass);
    p.angular_velocity = fixed ? Vec3::Zero() : Vec3(Q * I.cwiseInverse().asDiagonal() * Q.transpose() * spin);
    k.offset.clear(), k.rotation.clear();
    std::vector<Vec3> half;
    k.lo = Vec3::Constant(1e300), k.hi = Vec3::Constant(-1e300);
    for (int i : k.members) {
      k.offset.push_back(Q.transpose() * (s.bodies[i].position - centre));
      k.rotation.push_back(p.rotation.conjugate() * s.bodies[i].rotation);
      half.push_back(k.rotation.back().toRotationMatrix().cwiseAbs() * (s.bodies[i].size / 2));
      k.lo = k.lo.cwiseMin(k.offset.back() - half.back()), k.hi = k.hi.cwiseMax(k.offset.back() + half.back());
    }
    k.dims = ((k.hi - k.lo) / kCell).array().ceil().cast<int>().max(1);
    k.cells.assign(size_t(k.dims.prod()), {});
    for (size_t m = 0; m < k.members.size(); ++m) {
      Eigen::Vector3i a = ((k.offset[m] - half[m] - k.lo) / kCell).array().floor().cast<int>().max(0).min(k.dims.array() - 1);
      Eigen::Vector3i b = ((k.offset[m] + half[m] - k.lo) / kCell).array().floor().cast<int>().max(0).min(k.dims.array() - 1);
      for (int z = a.z(); z <= b.z(); ++z)
        for (int y = a.y(); y <= b.y(); ++y)
          for (int x = a.x(); x <= b.x(); ++x) k.cells[(z * k.dims.y() + y) * k.dims.x() + x].push_back(int(m));
    }
  }
  placeParts(s);
}

void BondNetwork::bounds(int c, Vec3& lo, Vec3& hi) const {
  const Cluster& k = clusters[c];
  Eigen::Matrix3d R = k.proxy.rotation.toRotationMatrix();
  Vec3 centre = k.proxy.position + R * (k.lo + k.hi) / 2, half = R.cwiseAbs() * (k.hi - k.lo) / 2;
  lo = centre - half, hi = centre + half;
}

void BondNetwork::membersNear(int c, const Vec3& lo, const Vec3& hi, std::vector<int>& out) const {
  const Cluster& k = clusters[c];
  Eigen::Matrix3d R = k.proxy.rotation.toRotationMatrix();
  Vec3 centre = R.transpose() * ((lo + hi) / 2 - k.proxy.position), half = R.transpose().cwiseAbs() * (hi - lo) / 2;
  Vec3 from = (centre - half - k.lo) / kCell, to = (centre + half - k.lo) / kCell;
  if ((to.array() < 0).any() || (from.array() >= k.dims.cast<double>().array()).any()) return;
  Eigen::Vector3i a = from.array().floor().cast<int>().max(0), b = to.array().floor().cast<int>().min(k.dims.array() - 1);
  size_t before = out.size();
  for (int z = a.z(); z <= b.z(); ++z)
    for (int y = a.y(); y <= b.y(); ++y)
      for (int x = a.x(); x <= b.x(); ++x)
        for (int m : k.cells[(z * k.dims.y() + y) * k.dims.x() + x]) out.push_back(k.members[m]);
  std::sort(out.begin() + before, out.end());
  out.erase(std::unique(out.begin() + before, out.end()), out.end());
}

void BondNetwork::placeParts(Scene& s) const {
  for (const Cluster& k : clusters) {
    const Body& p = k.proxy;
    Eigen::Matrix3d R = p.rotation.toRotationMatrix();
    for (size_t m = 0; m < k.members.size(); ++m) {
      Body& b = s.bodies[k.members[m]];
      b.position = p.position + R * k.offset[m];
      b.rotation = (p.rotation * k.rotation[m]).normalized();
      b.velocity = p.velocity + p.angular_velocity.cross(b.position - p.position);
      b.angular_velocity = p.angular_velocity;
    }
  }
}

// Load paths. In every cluster that rests on something, the parts held up from outside (by
// the ground or another body, last step) carry it. Every other part passes its weight plus
// what it received to its bonded neighbours one bond closer to a carrier (breadth-first
// distance), preferring those below it. Down a bond that is compression; sideways or up it is
// shear or tension, shared by those bonds, and above bond_strength each of them breaks.
void BondNetwork::checkLoads(const Scene& s) {
  double g = s.gravity.norm();
  if (!(g > 0) || supported.size() != s.bodies.size()) return;
  Vec3 down = s.gravity / g;
  constexpr double far = std::numeric_limits<double>::infinity();
  std::vector<double> distance(s.bodies.size(), far);
  // Cost of handing load over one bond: down is the natural path, sideways (shear) costs more,
  // up (hanging) the most. Distance = cheapest path to a carrier (Dijkstra).
  auto cost = [&](const Bond& e, int from) {
    double d = worldNormal(s, e, from).dot(down);
    return d > kAlong ? 1. : d < -kAlong ? 4. : 2.;
  };
  for (const Cluster& k : clusters) {
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
    for (int i : k.members)  // carriers: held up from outside, or fixed (anchored)
      if (supported[i] || s.bodies[i].fixed) distance[i] = 0, queue.push({0., i});
    if (queue.empty()) continue;  // flying or falling: no load
    while (!queue.empty()) {
      auto [d, j] = queue.top();
      queue.pop();
      if (d > distance[j]) continue;
      for (int bond : bondsOf[j]) {
        const Bond& e = bonds[bond];
        int i = e.a == j ? e.b : e.a;
        double through = d + cost(e, i);  // load of i would flow i -> j
        if (e.intact && through < distance[i]) distance[i] = through, queue.push({through, i});
      }
    }
    std::vector<int> order = k.members;
    std::sort(order.begin(), order.end(), [&](int a, int b) { return distance[a] > distance[b]; });
    std::vector<double> load(s.bodies.size(), 0);
    for (int i : order) load[i] += s.bodies[i].mass * g;
    for (int i : order) {
      if (distance[i] == 0 || distance[i] == far) continue;
      std::vector<int> closer, below;
      for (int bond : bondsOf[i]) {
        const Bond& e = bonds[bond];
        int j = e.a == i ? e.b : e.a;
        if (!e.intact || distance[j] >= distance[i]) continue;
        closer.push_back(bond);
        if (worldNormal(s, e, i).dot(down) > kAlong) below.push_back(bond);
      }
      const std::vector<int>& carriers = below.empty() ? closer : below;
      double share = load[i] / double(carriers.size());
      if (below.empty() && share > s.bond_strength) {
        for (int bond : carriers) breakBond(bond);
        continue;
      }
      for (int bond : carriers) load[bonds[bond].a == i ? bonds[bond].b : bonds[bond].a] += share;
    }
  }
}

void BondNetwork::prepare(Scene& s, double dt) {
  (void)dt;
  if (!(s.bond_strength > 0)) {
    if (!clusters.empty() || found) reset();
    return;
  }
  if (!found) findBonds(s), found = true, dirty = true;
  if (cluster.size() != s.bodies.size()) dirty = true;  // bodies added: their bonds come later
  if (dirty) buildClusters(s), dirty = false, stepsSinceLoadCheck = kLoadCheckSteps;
  if (++stepsSinceLoadCheck >= kLoadCheckSteps) {
    stepsSinceLoadCheck = 0;
    checkLoads(s);
    if (dirty) buildClusters(s), dirty = false, stepsSinceLoadCheck = kLoadCheckSteps;  // check again next step
  }
}

// A part's bonds hold an impulse of bond_strength x dt each. An impulse it can pass on in
// compression (a bonded neighbour lies ahead of it) only loads them with its sideways part.
bool BondNetwork::observe(const Scene& s, const std::vector<Vec3>& impulse, const std::vector<char>& held, double dt) {
  supported = held;
  bool broke = false;
  if (clusters.empty()) return false;
  for (size_t i = 0; i < impulse.size() && i < bondsOf.size(); ++i) {
    const Vec3& J = impulse[i];
    double size = J.norm();
    if (cluster[i] < 0 || !(size > 0)) continue;
    int intact = 0;
    double shear = size;
    for (int bond : bondsOf[i]) {
      if (!bonds[bond].intact) continue;
      ++intact;
      Vec3 n = worldNormal(s, bonds[bond], int(i));
      if (n.dot(J) > kAlong * size) shear = std::min(shear, (J - J.dot(n) * n).norm());
    }
    double hold = s.bond_strength * intact * dt;
    if (shear > hold || size > kCrush * hold) {
      for (int bond : bondsOf[i]) breakBond(bond);
      broke = true;
    }
  }
  return broke;
}
}
