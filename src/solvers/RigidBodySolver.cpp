// Rigid bodies: sequential impulses with accumulated, clamped impulses (Catto 2005/2006), warm
// started from the previous step, a split-impulse position correction, a sweep-and-prune broad
// phase and island sleeping. Theory, formulas and references: docs/RIGID_BODY.md.
#include "fft/solvers/RigidBodySolver.hpp"
#include "fft/solvers/BoxContact.hpp"
#include "fft/model/LakeTerrain.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <vector>
namespace fft {
namespace {

// Tuning constants (SI units), explained in docs/RIGID_BODY.md.
constexpr double kBounceSpeed = .01;  // m/s: slower impacts do not bounce (restitution off)
constexpr double kStickSpeed = .01;   // m/s: slower sliding counts as sticking (static friction)
constexpr double kSlop = 1e-4;        // m: overlap that is left alone so resting contacts persist
constexpr double kPushFactor = .2;    // fraction of the remaining overlap removed per step
constexpr double kMatchDistance = .02; // m: a contact this close to last step's is the same one
constexpr double kMatchNormal = .95;   // ... and its normal must be within ~18 degrees
constexpr double kBoundsMargin = 1e-6; // m: bounding boxes are padded by this (never misses a contact)
constexpr double kSleepSpeed = .01;    // m/s: slower bodies count as still ...
constexpr double kSleepSpin = .035;    // rad/s: ... (2 degrees/s) ...
constexpr double kTimeToSleep = .5;    // s: ... and an island still for this long falls asleep
constexpr int kRetries = 24;           // a step is solved at most this many extra times for parts knocked loose
constexpr double kGroundReach = .02;   // m: a bonded part this close to the ground stands on it (bonds)

// Split impulse: pseudo-velocities that only move positions, then are dropped.
struct Push {
  Vec3 velocity = Vec3::Zero(), angularVelocity = Vec3::Zero();
};

// What the solver needs to know about one body during a step. A bonded part moves with its
// cluster: `body` is then the cluster's proxy (BondNetwork), `part` the part itself.
struct Solid {
  Body* body;           // what moves
  const Body* part;     // shape, material and id of the contacts
  double inverseMass;
  Eigen::Matrix3d inverseInertia;                   // world space, fixed during the step
  Push* push;           // shared by the parts of one cluster

  Solid(Body& b, const Body& p, Push* x) : body(&b), part(&p), inverseMass(b.inverseMass()), inverseInertia(b.inverseInertia()), push(x) {}

  // Inverse of the mass "felt" when pushing at offset r along unit direction d:
  // 1/m + (r x d)^T I^-1 (r x d). Rotation makes the body feel lighter off-centre.
  double inverseMassAlong(const Vec3& r, const Vec3& d) const {
    Vec3 rd = r.cross(d);
    return inverseMass + rd.dot(inverseInertia * rd);
  }
  Vec3 velocityAt(const Vec3& r) const { return body->velocity + body->angular_velocity.cross(r); }
  Vec3 pushVelocityAt(const Vec3& r) const { return push->velocity + push->angularVelocity.cross(r); }
  void applyImpulse(const Vec3& r, const Vec3& impulse) {
    body->velocity += inverseMass * impulse;
    body->angular_velocity += inverseInertia * r.cross(impulse);
  }
  void applyAngularImpulse(const Vec3& angularImpulse) { body->angular_velocity += inverseInertia * angularImpulse; }
  void applyPushImpulse(const Vec3& r, const Vec3& impulse) {
    push->velocity += inverseMass * impulse;
    push->angularVelocity += inverseInertia * r.cross(impulse);
  }
};

// One contact point between solids a and b (index into the Solid list). Everything except
// the accumulated impulses is computed once, when the contact is found.
struct Contact {
  int a, b;
  Vec3 ra, rb;          // contact point minus each centre of mass
  Vec3 n;               // unit normal, from a towards b
  Vec3 t1, t2;          // unit tangents (t1 = sliding direction if sliding)
  double depth;         // overlap along n (m)
  double kn, kt1, kt2;  // effective inverse masses along n, t1, t2
  double bounceSpeed;   // separating speed restitution asks for (0: no bounce)
  double mu;            // friction coefficient now: static while sticking, else kinetic
  double kineticMu;     // a sticking contact that needs more than mu_s * normal impulse slides
  bool remembered = false;  // existed last step (warm started): its normal impulse is reliable
  bool impact = false;      // approached faster than kBounceSpeed when found (a collision, not resting)
  double rollingArm;    // rolling resistance c_rr * rolling radius: max torque per normal impulse (0: off)
  double kr1, kr2;      // inverse angular "mass" of the pair about t1, t2
  double normalImpulse = 0, tangentImpulse1 = 0, tangentImpulse2 = 0, pushImpulse = 0;  // accumulated
  double rollingImpulse1 = 0, rollingImpulse2 = 0;  // accumulated angular impulse about t1, t2
};

// Velocity of b's material point at the contact relative to a's.
Vec3 relativeVelocity(const std::vector<Solid>& solids, const Contact& c) {
  return solids[c.b].velocityAt(c.rb) - solids[c.a].velocityAt(c.ra);
}
void applyImpulse(std::vector<Solid>& solids, const Contact& c, const Vec3& impulse) {  // +impulse on b
  solids[c.a].applyImpulse(c.ra, -impulse);
  solids[c.b].applyImpulse(c.rb, impulse);
}

// Create a contact at world point p. Called before gravity is added, so the approach speed
// measured here is the speed of the impact itself and not this step's gravity kick.
void addContact(std::vector<Contact>& contacts, const std::vector<Solid>& solids, int a, int b, const Vec3& p,
                const Vec3& n, double depth, bool bodyValuesOnly = false) {
  const Solid &A = solids[a], &B = solids[b];
  Contact c;
  c.a = a, c.b = b, c.n = n, c.depth = depth;
  c.ra = p - A.body->position;
  c.rb = p - B.body->position;
  c.kn = A.inverseMassAlong(c.ra, n) + B.inverseMassAlong(c.rb, n);
  if (!(c.kn > 0)) return;  // two fixed bodies

  // Material of the pair: geometric means. A ground without a ground material takes b's values.
  const Body &x = bodyValuesOnly ? *B.part : *A.part, &y = *B.part;
  double restitution = std::sqrt(x.restitution * y.restitution);
  double staticFriction = std::sqrt(x.static_friction * y.static_friction);
  double kineticFriction = std::sqrt(x.friction * y.friction);

  Vec3 v = B.velocityAt(c.rb) - A.velocityAt(c.ra);
  double normalSpeed = v.dot(n);
  c.impact = normalSpeed < -kBounceSpeed;
  c.bounceSpeed = c.impact ? -restitution * normalSpeed : 0;

  Vec3 slide = v - normalSpeed * n;
  double slideSpeed = slide.norm();
  bool sticking = slideSpeed < kStickSpeed;
  c.mu = sticking ? staticFriction : kineticFriction;
  c.kineticMu = kineticFriction;
  c.t1 = sticking ? n.unitOrthogonal() : Vec3(slide / slideSpeed);
  c.t2 = n.cross(c.t1);
  c.kt1 = A.inverseMassAlong(c.ra, c.t1) + B.inverseMassAlong(c.rb, c.t1);
  c.kt2 = A.inverseMassAlong(c.ra, c.t2) + B.inverseMassAlong(c.rb, c.t2);

  // Rolling resistance (only where a sphere rolls): a torque against the relative rolling
  // speed of at most c_rr * R * normal impulse. R is the sphere's radius, or for two spheres
  // the effective radius Ra Rb / (Ra + Rb). Boxes and the ground count as flat (R = 0).
  double Ra = A.part->shape == "sphere" ? A.part->radius : 0, Rb = B.part->shape == "sphere" ? B.part->radius : 0;
  double rollingRadius = Ra > 0 && Rb > 0 ? Ra * Rb / (Ra + Rb) : std::max(Ra, Rb);
  c.rollingArm = std::sqrt(x.rolling_resistance * y.rolling_resistance) * rollingRadius;
  Eigen::Matrix3d K = A.inverseInertia + B.inverseInertia;
  c.kr1 = c.t1.dot(K * c.t1);
  c.kr2 = c.t2.dot(K * c.t2);
  if (!(c.kr1 > 0 && c.kr2 > 0)) c.rollingArm = 0;
  contacts.push_back(c);
}

// Offsets from the centre to the points that can touch the ground: the bottom of a sphere,
// or the 8 corners of a box (bit 0/1/2 of the index picks -/+ along the box's x/y/z axis).
std::vector<Vec3> contactOffsets(const Body& b) {
  if (b.shape != "box") return {Vec3(0, 0, -b.radius)};
  Eigen::Matrix3d R = b.rotation.toRotationMatrix();
  std::vector<Vec3> corners;
  for (int i = 0; i < 8; ++i)
    corners.push_back(R * Vec3((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1).cwiseProduct(b.size / 2));
  return corners;
}

// Sphere s against box x: the point of the box closest to the sphere's centre. The shapes are
// the parts' (a bonded box's own shape, not its cluster's proxy).
void sphereBox(std::vector<Contact>& contacts, const std::vector<Solid>& solids, int s, int x) {
  const Body &sphere = *solids[s].part, &box = *solids[x].part;
  Eigen::Matrix3d R = box.rotation.toRotationMatrix();
  Vec3 local = R.transpose() * (sphere.position - box.position), half = box.size / 2;
  Vec3 closest = local.cwiseMax(-half).cwiseMin(half);
  Vec3 offset = local - closest, normal;
  double depth;
  if (offset.squaredNorm() > 0) {  // centre outside the box
    double distance = offset.norm();
    if (distance >= sphere.radius) return;
    normal = R * offset / distance;
    depth = sphere.radius - distance;
  } else {  // centre inside the box: leave through the nearest face
    box.contains(sphere.position, normal, depth);
    closest = R.transpose() * (sphere.position + depth * normal - box.position);
    depth += sphere.radius;
  }
  addContact(contacts, solids, x, s, box.position + R * closest, normal, depth);
}

// Axis-aligned bounding box of a body (a box's extent along a world axis is |R| times its half
// size), padded by kBoundsMargin.
struct Bounds {
  Vec3 lo, hi;
};
Bounds bounds(const Body& b) {
  Vec3 half = b.shape == "box" ? Vec3(b.rotation.toRotationMatrix().cwiseAbs() * (b.size / 2)) : Vec3::Constant(b.radius);
  half.array() += kBoundsMargin;
  return {b.position - half, b.position + half};
}

bool overlap(const Bounds& a, const Bounds& b) {
  return (a.lo.array() <= b.hi.array()).all() && (b.lo.array() <= a.hi.array()).all();
}

// Broad phase, sweep and prune (Baraff 1992, Cohen et al. 1995) over the free bodies and the
// bonded clusters (one box each): sort the boxes by their lowest x, then sweep: a box can only
// overlap the following boxes that start before it ends in x; of those, keep the ones that
// overlap in y and z too. Where a box meets a cluster, the cluster's part grid
// (BondNetwork::membersNear) gives the parts it may touch. A body is contained in its box, so
// two bodies that touch always have overlapping boxes: no contact is missed. Pairs inside a
// cluster are never listed. The candidate pairs are returned sorted (i < k, by i then k), so
// the Gauss-Seidel order does not depend on the sweep.
std::vector<std::pair<int, int>> candidatePairs(const Scene& s, const BondNetwork& bonds) {
  int n = int(s.bodies.size()), clusters = bonds.clusterCount();
  std::vector<Bounds> box(n + clusters);  // bodies, then clusters
  std::vector<int> order;  // removed bodies (eaten fruit) and soft-fruit stand-ins take no part
  for (int i = 0; i < n; ++i)
    if (!s.bodies[i].removed && !s.bodies[i].soft && bonds.clusterOf(i) < 0) box[i] = bounds(s.bodies[i]), order.push_back(i);
  for (int c = 0; c < clusters; ++c) {
    bonds.bounds(c, box[n + c].lo, box[n + c].hi);
    box[n + c].lo.array() -= kBoundsMargin, box[n + c].hi.array() += kBoundsMargin;
    order.push_back(n + c);
  }
  std::sort(order.begin(), order.end(), [&](int i, int k) { return box[i].lo.x() < box[k].lo.x(); });
  std::vector<std::pair<int, int>> pairs;
  std::vector<int> near;
  auto withCluster = [&](int c, int body, const Bounds& b) {  // body (not in c) against cluster c's parts
    near.clear();
    bonds.membersNear(c, b.lo, b.hi, near);
    for (int i : near)
      if (overlap(bounds(s.bodies[i]), b)) pairs.push_back(std::minmax(i, body));
  };
  int m = int(order.size());
  for (int p = 0; p < m; ++p) {
    const Bounds& a = box[order[p]];
    for (int q = p + 1; q < m && box[order[q]].lo.x() <= a.hi.x(); ++q) {
      const Bounds& b = box[order[q]];
      if (!overlap(a, b)) continue;
      int i = std::min(order[p], order[q]), k = std::max(order[p], order[q]);
      if (k < n) pairs.emplace_back(i, k);  // two free bodies
      else if (i < n) withCluster(k - n, i, box[i]);
      else {  // two clusters: the parts of the smaller one against the other's grid
        int small = i - n, large = k - n;
        if (bonds.members(small).size() > bonds.members(large).size()) std::swap(small, large);
        for (int x : bonds.members(small)) {
          Bounds bx = bounds(s.bodies[x]);
          if (overlap(bx, box[n + large])) withCluster(large, x, bx);
        }
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  return pairs;
}

// The ground under a point: the plane z = ground_z, and on the showcase terrain also the
// terrain's collision mesh. Returns the depth of p below it (> 0: touching) and its normal.
double groundDepth(const Scene& s, const Vec3& p, Vec3& normal) {
  normal = Vec3::UnitZ();
  double depth = s.ground_z - p.z();
  if (s.lakeTerrain) {
    Vec3 n;
    double terrain = (LakeTerrain::surfaceAt(p.x(), p.y(), n) - p.z()) * n.z();  // distance to the triangle's plane
    if (terrain > depth) depth = terrain, normal = n;
  }
  return depth;
}

// All contacts at the start of the step. The ground is the last Solid. island[i] >= 0 marks a
// sleeping body: it gets no contacts, except that touching an awake body adds its island to
// `wake` (the caller wakes it and searches again).
std::vector<Contact> findContacts(const Scene& s, const std::vector<Solid>& solids, const std::vector<int>& island,
                                  std::vector<int>& wake, const BondNetwork& bonds) {
  std::vector<Contact> contacts;
  int ground = int(s.bodies.size());
  bool groundHasMaterial = !s.ground_material.empty();
  for (int i = 0; i < ground; ++i) {
    const Body& b = s.bodies[i];
    if (b.fixed || b.removed || b.soft || island[i] >= 0) continue;
    if (b.shape != "box" && s.lakeTerrain) {  // a sphere touches a slope along its normal
      Vec3 n;
      LakeTerrain::surfaceAt(b.position.x(), b.position.y(), n);
      Vec3 normal, p = b.position - b.radius * n;
      double depth = groundDepth(s, p, normal);
      if (depth > 0) addContact(contacts, solids, ground, i, p, normal, depth, !groundHasMaterial);
      continue;
    }
    for (const Vec3& r : contactOffsets(b)) {
      Vec3 normal;
      double depth = groundDepth(s, b.position + r, normal);
      if (depth > 0) addContact(contacts, solids, ground, i, b.position + r, normal, depth, !groundHasMaterial);
    }
  }
  // Can body i push something? An awake free body, or a fixed body that is being moved.
  auto mover = [&](int i) {
    const Body& b = s.bodies[i];
    return island[i] < 0 && (!b.fixed || b.velocity.squaredNorm() + b.angular_velocity.squaredNorm() > 0);
  };
  auto reach = [](const Body& x) { return x.shape == "box" ? x.size.norm() / 2 : x.radius; };
  for (auto [i, k] : candidatePairs(s, bonds)) {
    const Body &a = s.bodies[i], &b = s.bodies[k];
    if ((a.fixed && b.fixed) || (a.position - b.position).norm() >= reach(a) + reach(b)) continue;
    if (!mover(i) && !mover(k)) continue;  // nothing awake here: asleep and/or fixed
    size_t before = contacts.size();
    bool aBox = a.shape == "box", bBox = b.shape == "box";
    if (aBox && bBox) {
      for (const ContactPoint& c : boxBoxContacts(a, b)) addContact(contacts, solids, i, k, c.point, c.normal, c.depth);
    } else if (aBox || bBox) {
      aBox ? sphereBox(contacts, solids, k, i) : sphereBox(contacts, solids, i, k);
    } else {
      Vec3 d = b.position - a.position;
      double distance = d.norm(), depth = a.radius + b.radius - distance;
      if (depth <= 0) continue;
      Vec3 n = distance > 1e-9 ? Vec3(d / distance) : Vec3::UnitX();
      addContact(contacts, solids, i, k, a.position + n * (a.radius - depth / 2), n, depth);
    }
    if (contacts.size() > before)
      for (int x : {i, k})
        if (island[x] >= 0) wake.push_back(island[x]);
  }
  return contacts;
}

// Friction of one contact: the impulse that would stop sliding, added to the running total,
// which must stay inside the friction disk |total| <= mu * normal impulse (Coulomb).
// `wanted` is the unclamped new total; the clamping and the static -> kinetic switch are shared
// by the single-contact and the two-point solve.
void clampFriction(std::vector<Solid>& solids, Contact& c, Eigen::Vector2d total, bool mayStartSliding = true) {
  Eigen::Vector2d old(c.tangentImpulse1, c.tangentImpulse2);
  double limit = c.mu * c.normalImpulse;
  if (total.norm() > limit) {
    // Static friction is not enough: the contact starts sliding. Only a remembered contact may
    // decide this; a new one's normal impulse is still building up during the iterations.
    if (mayStartSliding && c.mu > c.kineticMu && c.remembered) {
      c.mu = c.kineticMu;
      limit = c.mu * c.normalImpulse;
    }
    total *= limit / total.norm();
  }
  applyImpulse(solids, c, (total.x() - old.x()) * c.t1 + (total.y() - old.y()) * c.t2);
  c.tangentImpulse1 = total.x(), c.tangentImpulse2 = total.y();
}
// The new friction total one contact asks for on its own: the impulse that stops its sliding.
Eigen::Vector2d wantedFriction(const std::vector<Solid>& solids, const Contact& c) {
  Vec3 v = relativeVelocity(solids, c);
  return Eigen::Vector2d(c.tangentImpulse1 - v.dot(c.t1) / c.kt1, c.tangentImpulse2 - v.dot(c.t2) / c.kt2);
}
void solveFriction(std::vector<Solid>& solids, Contact& c, bool mayStartSliding = true) {
  clampFriction(solids, c, wantedFriction(solids, c), mayStartSliding);
}

// Rolling resistance: the angular impulse that would stop the relative rolling, its total
// clamped to the disk |total| <= c_rr R * normal impulse. Skipped entirely when off.
void solveRolling(std::vector<Solid>& solids, Contact& c) {
  if (!(c.rollingArm > 0)) return;
  Vec3 w = solids[c.b].body->angular_velocity - solids[c.a].body->angular_velocity;
  Eigen::Vector2d oldRoll(c.rollingImpulse1, c.rollingImpulse2);
  Eigen::Vector2d roll = oldRoll - Eigen::Vector2d(w.dot(c.t1) / c.kr1, w.dot(c.t2) / c.kr2);
  double rollLimit = c.rollingArm * c.normalImpulse;
  if (roll.norm() > rollLimit) roll *= rollLimit / roll.norm();
  Vec3 angular = (roll.x() - oldRoll.x()) * c.t1 + (roll.y() - oldRoll.y()) * c.t2;
  solids[c.a].applyAngularImpulse(-angular);
  solids[c.b].applyAngularImpulse(angular);
  c.rollingImpulse1 = roll.x(), c.rollingImpulse2 = roll.y();
}

// Normal: reach the target separating speed; the running total may only push (>= 0).
void solveNormal(std::vector<Solid>& solids, Contact& c) {
  double normalSpeed = relativeVelocity(solids, c).dot(c.n);
  double normalTotal = std::max(c.normalImpulse + (c.bounceSpeed - normalSpeed) / c.kn, 0.);
  applyImpulse(solids, c, (normalTotal - c.normalImpulse) * c.n);
  c.normalImpulse = normalTotal;
}

// One Gauss-Seidel update of one contact's velocities. Friction first, the normal last,
// because not penetrating matters more than friction.
void solveVelocity(std::vector<Solid>& solids, Contact& c) {
  solveFriction(solids, c);
  solveRolling(solids, c);
  solveNormal(solids, c);
}

// Split impulse: the same normal update on the pseudo-velocities, aiming at a separating
// speed that removes kPushFactor of the overlap (beyond kSlop) in this step.
double pushTarget(const Contact& c, double dt) { return kPushFactor * std::max(c.depth - kSlop, 0.) / dt; }
double pushSpeed(const std::vector<Solid>& solids, const Contact& c) {
  return (solids[c.b].pushVelocityAt(c.rb) - solids[c.a].pushVelocityAt(c.ra)).dot(c.n);
}
void applyPush(std::vector<Solid>& solids, Contact& c, double total) {
  solids[c.a].applyPushImpulse(c.ra, -(total - c.pushImpulse) * c.n);
  solids[c.b].applyPushImpulse(c.rb, (total - c.pushImpulse) * c.n);
  c.pushImpulse = total;
}
void solvePush(std::vector<Solid>& solids, Contact& c, double dt) {
  applyPush(solids, c, std::max(c.pushImpulse + (pushTarget(c, dt) - pushSpeed(solids, c)) / c.kn, 0.));
}

// ---- Two-point joint solve ---------------------------------------------------------------
// A body pair that touches at exactly two points (an edge on the ground or on another box)
// is solved as one small problem instead of one point after the other. Solving the points in
// turn lets the first one take the whole correction, which turns the body a little about the
// normal; the second one then corrects that, and so on. With finite passes a remainder is left
// that leans the same way every step (a plank sliding on an edge drifts sideways, ~4 mm in 1 s
// at 10 passes). Solving both together gives the same answer the passes converge to, so the
// physics (both points of one step act simultaneously) is unchanged; docs/RIGID_BODY.md 4.7.

// How much a unit impulse along d at point q (offsets qa, qb) changes the relative velocity
// along e at point p (offsets pa, pb): 1/m e.d + (pa x e).I^-1 (qa x d) for each body.
double coupling(const std::vector<Solid>& solids, const Contact& p, const Vec3& e, const Contact& q, const Vec3& d) {
  const Solid &A = solids[p.a], &B = solids[p.b];
  return (A.inverseMass + B.inverseMass) * e.dot(d) + p.ra.cross(e).dot(A.inverseInertia * q.ra.cross(d)) +
         p.rb.cross(e).dot(B.inverseInertia * q.rb.cross(d));
}

// A 2x2 matrix is used only if it is well conditioned (Box2D's test, k11^2 < 1000 det): two
// points almost on top of each other make it nearly singular.
constexpr double kMaxCondition = 1000;
constexpr double kRegularize = 1e-9;  // eps for the singular friction system, relative to its trace

// Two normal impulses that may only push: find totals x >= 0 with the speeds after,
// w = speed + K (x - old) >= target, and x_i (w_i - target_i) = 0 (a linear complementarity
// problem). With two points there are only four cases: both push, only the first, only the
// second, neither; the first valid one is the solution (Catto, Box2D v2 b2ContactSolver).
bool solveTwoNormals(const Eigen::Matrix2d& K, const Eigen::Vector2d& speed, const Eigen::Vector2d& target,
                     const Eigen::Vector2d& old, Eigen::Vector2d& x) {
  if (!(K(0, 0) * K(0, 0) < kMaxCondition * K.determinant())) return false;
  Eigen::Vector2d b = speed - target - K * old;  // speed after (minus target) = K x + b
  x = -K.inverse() * b;                         // both push
  if (x.minCoeff() >= 0) return true;
  x = Eigen::Vector2d(-b[0] / K(0, 0), 0);      // only the first
  if (x[0] >= 0 && K(1, 0) * x[0] + b[1] >= 0) return true;
  x = Eigen::Vector2d(0, -b[1] / K(1, 1));      // only the second
  if (x[1] >= 0 && K(0, 1) * x[1] + b[0] >= 0) return true;
  x.setZero();                                  // neither
  return b.minCoeff() >= 0;
}

void solvePairVelocity(std::vector<Solid>& solids, Contact& c1, Contact& c2) {
  // Friction, first try: both points stick. Then the friction impulses solve the linear system
  // K dx = -v (two tangents per point: 4 x 4) that stops both points sliding at once.
  // K is always singular: two points of one rigid body have the same velocity along the line
  // joining them, so only the sum of their friction impulses along that line is determined, not
  // the split (statically indeterminate). The minimum-norm solution splits that part equally;
  // it is computed as the limit of (K + eps I) dx = -v for a tiny eps (kRegularize of K's
  // trace), which is cheaper than a pseudo-inverse and differs from it by ~1e-7.
  const Vec3 d[4] = {c1.t1, c1.t2, c2.t1, c2.t2};
  const Contact* at[4] = {&c1, &c1, &c2, &c2};
  Eigen::Matrix4d K;
  Eigen::Vector4d v;
  for (int i = 0; i < 4; ++i) {
    v[i] = relativeVelocity(solids, *at[i]).dot(d[i]);
    for (int j = 0; j < 4; ++j) K(i, j) = coupling(solids, *at[i], d[i], *at[j], d[j]);
  }
  Eigen::Vector2d total1 = wantedFriction(solids, c1), total2 = wantedFriction(solids, c2);  // fallback
  Eigen::LDLT<Eigen::Matrix4d> ldlt(K + kRegularize * K.trace() * Eigen::Matrix4d::Identity());
  if (K.trace() > 0 && ldlt.info() == Eigen::Success) {
    Eigen::Vector4d dx = ldlt.solve(-v);
    total1 = Eigen::Vector2d(c1.tangentImpulse1 + dx[0], c1.tangentImpulse2 + dx[1]);
    total2 = Eigen::Vector2d(c2.tangentImpulse1 + dx[2], c2.tangentImpulse2 + dx[3]);
  }
  bool fits1 = total1.norm() <= c1.mu * c1.normalImpulse, fits2 = total2.norm() <= c2.mu * c2.normalImpulse;
  if (fits1 && fits2) {
    clampFriction(solids, c1, total1), clampFriction(solids, c2, total2);
  } else {
    // At least one point slides. Its friction must oppose its own sliding (Coulomb), which the
    // joint solution clamped to the disk would not do, so each point is updated on its own,
    // in both orders (1 then 2, 2 then 1) from the same start, and the two results averaged:
    // neither point goes first, the average stays inside both friction disks, and for the
    // undetermined part along the line it is again the equal split. Which points start sliding
    // (static -> kinetic) is decided here, from the joint solution, not inside one order.
    for (auto [c, fits] : {std::pair{&c1, fits1}, std::pair{&c2, fits2}})
      if (!fits && c->mu > c->kineticMu && c->remembered) c->mu = c->kineticMu;
    Body &A = *solids[c1.a].body, &B = *solids[c1.b].body;
    const Vec3 vA = A.velocity, wA = A.angular_velocity, vB = B.velocity, wB = B.angular_velocity;
    const Eigen::Vector2d old1(c1.tangentImpulse1, c1.tangentImpulse2), old2(c2.tangentImpulse1, c2.tangentImpulse2);
    auto restart = [&] {
      A.velocity = vA, A.angular_velocity = wA, B.velocity = vB, B.angular_velocity = wB;
      c1.tangentImpulse1 = old1.x(), c1.tangentImpulse2 = old1.y(), c2.tangentImpulse1 = old2.x(), c2.tangentImpulse2 = old2.y();
    };
    solveFriction(solids, c1, false), solveFriction(solids, c2, false);
    const Eigen::Vector2d first1(c1.tangentImpulse1, c1.tangentImpulse2), first2(c2.tangentImpulse1, c2.tangentImpulse2);
    restart();
    solveFriction(solids, c2, false), solveFriction(solids, c1, false);
    const Eigen::Vector2d second1(c1.tangentImpulse1, c1.tangentImpulse2), second2(c2.tangentImpulse1, c2.tangentImpulse2);
    restart();
    clampFriction(solids, c1, (first1 + second1) / 2, false), clampFriction(solids, c2, (first2 + second2) / 2, false);
  }
  solveRolling(solids, c1), solveRolling(solids, c2);

  // Normal impulses together.
  Eigen::Matrix2d N;
  N << c1.kn, coupling(solids, c1, c1.n, c2, c2.n), coupling(solids, c2, c2.n, c1, c1.n), c2.kn;
  Eigen::Vector2d speed(relativeVelocity(solids, c1).dot(c1.n), relativeVelocity(solids, c2).dot(c2.n));
  Eigen::Vector2d old(c1.normalImpulse, c2.normalImpulse), x;
  if (solveTwoNormals(N, speed, Eigen::Vector2d(c1.bounceSpeed, c2.bounceSpeed), old, x)) {
    applyImpulse(solids, c1, (x[0] - old[0]) * c1.n), applyImpulse(solids, c2, (x[1] - old[1]) * c2.n);
    c1.normalImpulse = x[0], c2.normalImpulse = x[1];
  } else {
    solveNormal(solids, c1), solveNormal(solids, c2);
  }
}

void solvePairPush(std::vector<Solid>& solids, Contact& c1, Contact& c2, double dt) {
  Eigen::Matrix2d N;
  N << c1.kn, coupling(solids, c1, c1.n, c2, c2.n), coupling(solids, c2, c2.n, c1, c1.n), c2.kn;
  Eigen::Vector2d speed(pushSpeed(solids, c1), pushSpeed(solids, c2)), x;
  Eigen::Vector2d target(pushTarget(c1, dt), pushTarget(c2, dt)), old(c1.pushImpulse, c2.pushImpulse);
  if (solveTwoNormals(N, speed, target, old, x)) applyPush(solids, c1, x[0]), applyPush(solids, c2, x[1]);
  else solvePush(solids, c1, dt), solvePush(solids, c2, dt);
}

// One pass over all contacts, body pair by body pair: one point on its own, two points with the
// joint solve, three or more as a group (below). Contacts of one body pair are consecutive in
// the list (findContacts adds them pair by pair).
template <class Pair, class Single, class Group>
void forEachGroup(std::vector<Contact>& contacts, Pair pair, Single single, Group group) {
  for (size_t j = 0; j < contacts.size();) {
    size_t e = j + 1;
    while (e < contacts.size() && contacts[e].a == contacts[j].a && contacts[e].b == contacts[j].b) ++e;
    if (e - j == 1) single(contacts[j]);
    else if (e - j == 2) pair(contacts[j], contacts[j + 1]);
    else group(contacts.begin() + j, contacts.begin() + e);
    j = e;
  }
}

// Three or more points (a face, or two edges at once): statically indeterminate (several
// impulse splits give the same motion), so there is no small exact solve. The motion they lead
// to is unique, though, and the passes converge to it; only the remainder after a few passes
// depends on the order. At an impact (a new contact that approached faster than kBounceSpeed)
// the impulses change completely within one step, so the group is passed over until its
// impulses change by less than kGroupTolerance of the largest normal impulse, at most
// kGroupPasses times. Resting groups (warm started, already close) and slow touches get one
// pass like every other contact.
constexpr int kGroupPasses = 30;
constexpr double kGroupTolerance = 1e-8;
void solveGroupVelocity(std::vector<Solid>& solids, std::vector<Contact>::iterator begin, std::vector<Contact>::iterator end) {
  bool impact = false;
  for (auto c = begin; c != end; ++c) impact |= c->impact && !c->remembered;
  for (int pass = 0; pass < (impact ? kGroupPasses : 1); ++pass) {
    double change = 0, size = 0;
    for (auto c = begin; c != end; ++c) {
      double n = c->normalImpulse, t1 = c->tangentImpulse1, t2 = c->tangentImpulse2;
      solveVelocity(solids, *c);
      change = std::max({change, std::abs(c->normalImpulse - n), std::abs(c->tangentImpulse1 - t1), std::abs(c->tangentImpulse2 - t2)});
      size = std::max(size, c->normalImpulse);
    }
    if (change <= kGroupTolerance * size) break;
  }
}

// Key of a contact's body pair in the memory ("" = ground, which is always body a).
std::pair<std::string, std::string> pairKey(const std::vector<Solid>& solids, const Contact& c) {
  return {solids[c.a].part->id, solids[c.b].part->id};
}

// Torque-free rotation over dt (after the contacts, nothing turns the body): its angular
// momentum in world space, L = I_world w, stays constant while the body turns. I_world = R I R^T
// turns with the body, so for a box spinning about a non-principal axis w changes (it tumbles);
// keeping w constant instead would be wrong. Splitting method (McLachlan 1993; Dullweber,
// Leimkuhler & McLachlan 1997; Fasso 2003): with M = R^T L (body frame), the kinetic energy
//   T = |M|^2 / (2 I_r) + sum over the other two axes k of (1/I_k - 1/I_r) M_k^2 / 2
// is a sum of parts whose motions are exact rotations: about L at the rate |L| / I_r, and about
// body axis k at the rate (1/I_k - 1/I_r) M_k. Composed symmetrically (half, half, full, half,
// half) the step is second order and time reversible, L is kept to round-off and the energy
// stays within a small, non-growing error. Reference axis r: the largest moment, or one of two
// equal moments (then the step is exact: a symmetric top's motion is a sum of commuting parts).
// (Spheres and cubes, all moments equal, never get here: w = L / I is constant, one exact turn.)
void rotateFree(Body& b, double dt) {
  const Vec3 I = b.localInertia();
  int r = 0;
  for (int k = 1; k < 3; ++k) if (I[k] > I[r]) r = k;
  const double tie = 1e-12 * I[r];
  for (int k = 0; k < 3; ++k)
    for (int j = k + 1; j < 3; ++j) if (std::abs(I[k] - I[j]) <= tie) r = k;
  const int j = (r + 1) % 3, k = (r + 2) % 3;
  const Vec3 L = b.rotation * I.cwiseProduct(b.rotation.conjugate() * b.angular_velocity);
  const double size = L.norm();
  if (size < 1e-300) return;
  auto aboutBodyAxis = [&](int axis, double h) {
    double M = (b.rotation.conjugate() * L)[axis];
    b.rotation = b.rotation * Eigen::Quaterniond(Eigen::AngleAxisd(h * (1 / I[axis] - 1 / I[r]) * M, Vec3::Unit(axis)));
  };
  aboutBodyAxis(j, dt / 2), aboutBodyAxis(k, dt / 2);
  b.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(dt * size / I[r], L / size)) * b.rotation;
  aboutBodyAxis(k, dt / 2), aboutBodyAxis(j, dt / 2);
  b.rotation.normalize();
  b.angular_velocity = b.rotation * I.cwiseInverse().cwiseProduct(b.rotation.conjugate() * L);  // w = I_world^-1 L
}

// Position update: symplectic Euler with the new velocity plus the push pseudo-velocity; the
// rotation is the torque-free turn above, then the push turn. The push only corrects the
// orientation (split impulse): it is not physical motion, so it does not change L; w is
// re-derived from L for the corrected orientation.
void integratePosition(const Solid& x, double dt) {
  Body& b = *x.body;
  b.position += (b.velocity + x.push->velocity) * dt;
  const Vec3 I = b.localInertia();
  const bool isotropic = (I.maxCoeff() - I.minCoeff()) <= 1e-12 * I.maxCoeff();
  if (isotropic) {  // sphere or cube: one turn by w + push (bit-identical to the old update)
    Vec3 w = b.angular_velocity + x.push->angularVelocity;
    double spin = w.norm();
    if (spin > 1e-12) b.rotation = (Eigen::Quaterniond(Eigen::AngleAxisd(spin * dt, w / spin)) * b.rotation).normalized();
    return;
  }
  const Vec3 L = b.rotation * I.cwiseProduct(b.rotation.conjugate() * b.angular_velocity);
  rotateFree(b, dt);
  const Vec3& p = x.push->angularVelocity;
  double push = p.norm();
  if (push > 1e-12) {
    b.rotation = (Eigen::Quaterniond(Eigen::AngleAxisd(push * dt, p / push)) * b.rotation).normalized();
    b.angular_velocity = b.rotation * I.cwiseInverse().cwiseProduct(b.rotation.conjugate() * L);
  }
}
}  // namespace

void RigidBodySolver::step(Scene& s, double dt) {
  Body ground;  // the plane z = ground_z as an immovable body (fixed: zero inverse mass)
  ground.id = "";
  ground.shape = "box";  // flat: no rolling radius
  ground.fixed = true;
  ground.position = Vec3(0, 0, s.ground_z);
  if (!s.ground_material.empty()) {  // the ground's own coefficients (else: each body's)
    const auto& m = std::get<RigidMaterial>(s.materials.at(s.ground_material));
    ground.friction = m.friction, ground.static_friction = m.static_friction, ground.restitution = m.restitution;
    ground.rolling_resistance = m.rolling_resistance;
  }
  const int n = int(s.bodies.size());
  // Velocities at the start: a step in which an impact knocks parts out of their cluster is
  // solved again with those parts free; otherwise the cluster would take the whole blow.
  std::vector<std::pair<Vec3, Vec3>> start(n);
  for (int i = 0; i < n; ++i) start[i] = {s.bodies[i].velocity, s.bodies[i].angular_velocity};
  int clusters = 0;
  std::vector<Push> pushes;
  std::vector<Solid> solids;
  std::vector<int> island;
  std::vector<Contact> contacts;
  auto clusterAwake = [&](int c) { return !bonds.proxy(c).fixed && island[bonds.members(c).front()] < 0; };
  for (int attempt = 0;; ++attempt) {
  bonds.prepare(s, dt);  // clusters of bonded parts: one proxy body each
  clusters = bonds.clusterCount();
  pushes.assign(n + 1 + clusters, Push());
  solids.clear();
  solids.reserve(n + 1);
  for (int i = 0; i < n; ++i) {
    int c = bonds.clusterOf(i);
    if (c >= 0) solids.emplace_back(bonds.proxy(c), s.bodies[i], &pushes[n + 1 + c]);
    else solids.emplace_back(s.bodies[i], s.bodies[i], &pushes[i]);
  }
  solids.emplace_back(ground, ground, &pushes[n]);

  // Sleeping: which bodies are asleep (island >= 0)? Anything that changed a sleeping body
  // from outside (a fly's thrust, biting, the editor) wakes its island.
  island.assign(n, -1);
  if (!s.sleeping) sleepStates.clear();
  if (s.sleeping) matchSleepStates(s);
  for (int i = 0; i < n && s.sleeping; ++i) {
    const Body& b = s.bodies[i];
    SleepState& z = sleepStates[i];
    if (z.island < 0) continue;
    bool untouched = b.velocity.isZero(0) && b.angular_velocity.isZero(0) && b.position == z.position &&
                     b.rotation.coeffs() == z.rotation.coeffs() && b.radius == z.radius && b.size == z.size;
    if (untouched) island[i] = z.island;
    else wakeIsland(z.island);
  }

  for (;;) {  // 1. contacts (before gravity); repeated if a sleeper is hit
    std::vector<int> wake;
    contacts = findContacts(s, solids, island, wake, bonds);
    if (wake.empty()) break;
    for (int w : wake) wakeIsland(w);
    for (int i = 0; i < n; ++i)
      if (island[i] >= 0 && sleepStates[i].island < 0) island[i] = -1;
  }

  // Warm starting: a contact that existed last step (same bodies, point within kMatchDistance
  // where body b carried it, similar normal) starts from last step's impulses.
  for (Contact& c : contacts) {
    auto found = remembered.find(pairKey(solids, c));
    if (found == remembered.end()) continue;
    const Body& b = *solids[c.b].body;
    Vec3 point = b.position + c.rb;
    const Memory* best = nullptr;
    double bestDistance = kMatchDistance;
    for (const Memory& m : found->second) {
      double distance = (b.position + b.rotation * m.localPoint - point).norm();
      if (distance < bestDistance && m.normal.dot(c.n) > kMatchNormal) best = &m, bestDistance = distance;
    }
    if (!best) continue;
    c.remembered = true;
    c.normalImpulse = best->normalImpulse;
    c.tangentImpulse1 = best->tangentImpulse.dot(c.t1);  // last friction impulse, projected
    c.tangentImpulse2 = best->tangentImpulse.dot(c.t2);  // onto this step's tangent plane
    if (c.rollingArm > 0) c.rollingImpulse1 = best->rollingImpulse.dot(c.t1), c.rollingImpulse2 = best->rollingImpulse.dot(c.t2);
  }

  for (int i = 0; i < n; ++i)                                // 2. gravity
    if (!s.bodies[i].fixed && !s.bodies[i].removed && !s.bodies[i].soft && island[i] < 0 && bonds.clusterOf(i) < 0)
      s.bodies[i].velocity += s.gravity * dt;
  for (int c = 0; c < clusters; ++c)
    if (clusterAwake(c)) bonds.proxy(c).velocity += s.gravity * dt;
  for (const Contact& c : contacts) {                        // 3. velocity impulses: apply the
    applyImpulse(solids, c, c.normalImpulse * c.n + c.tangentImpulse1 * c.t1 + c.tangentImpulse2 * c.t2);
    Vec3 rolling = c.rollingImpulse1 * c.t1 + c.rollingImpulse2 * c.t2;
    solids[c.a].applyAngularImpulse(-rolling);
    solids[c.b].applyAngularImpulse(rolling);
  }
  for (int i = 0; i < s.solver_iterations; ++i)              //    warm start, then iterate
    forEachGroup(contacts, [&](Contact& c1, Contact& c2) { solvePairVelocity(solids, c1, c2); },
                 [&](Contact& c) { solveVelocity(solids, c); },
                 [&](auto begin, auto end) { solveGroupVelocity(solids, begin, end); });
  if (s.bond_strength > 0) {  // bonds: collisions and supports of each part from outside its cluster
    std::vector<Vec3> impact(n, Vec3::Zero());
    std::vector<char> supported(n, 0);
    Vec3 up = s.gravity.norm() > 0 ? Vec3(-s.gravity.normalized()) : Vec3::UnitZ();
    // Foundations: the ground, fixed bodies, clusters. Loose bodies (debris, a thrown ball) are not.
    auto foundation = [&](int x) { return x == n || s.bodies[x].fixed || bonds.clusterOf(x) >= 0; };
    for (const Contact& c : contacts) {
      // Blows: collisions, and any push of a loose body (a knocked-out brick shoved on by the
      // ball). A foundation's steady push (the weight on the ground) is the load check's job.
      Vec3 P = c.normalImpulse * c.n + c.tangentImpulse1 * c.t1 + c.tangentImpulse2 * c.t2;
      if (c.b < n && (c.impact || !foundation(c.a))) impact[c.b] += P;
      if (c.a < n && (c.impact || !foundation(c.b))) impact[c.a] -= P;
      // n points from a to b: a holds b up. Only foundations count, not loose debris wedged
      // under a wall.
      if (c.b < n && c.n.dot(up) > .5 && foundation(c.a)) supported[c.b] = 1;
      if (c.a < n && c.n.dot(up) < -.5 && foundation(c.b)) supported[c.a] = 1;
    }
    // A cluster rocking on the ground lifts parts of its base off for a moment: parts within
    // kGroundReach of the ground still count as standing on it (its base course stays a foundation).
    for (int i = 0; i < n; ++i)
      if (bonds.clusterOf(i) >= 0 && !supported[i] && island[i] < 0) {
        Vec3 normal;
        for (const Vec3& r : contactOffsets(s.bodies[i]))
          if (groundDepth(s, s.bodies[i].position + r, normal) > -kGroundReach) { supported[i] = 1; break; }
      }
    if (bonds.observe(s, impact, supported, dt) && attempt < kRetries) {  // knocked out: again
      for (int i = 0; i < n; ++i) s.bodies[i].velocity = start[i].first, s.bodies[i].angular_velocity = start[i].second;
      continue;
    }
  }
  break;
  }
  for (int i = 0; i < s.solver_iterations; ++i)              // 4. overlap removal
    forEachGroup(contacts, [&](Contact& c1, Contact& c2) { solvePairPush(solids, c1, c2, dt); },
                 [&](Contact& c) { solvePush(solids, c, dt); },
                 [&](auto begin, auto end) { for (auto c = begin; c != end; ++c) solvePush(solids, *c, dt); });

  // Remember this step's impulses for the next step; a sleeping body keeps its old ones, so a
  // stack that is woken up starts with its load.
  auto asleep = [&](const std::string& id) {
    auto it = sleepIndex.find(id);
    return it != sleepIndex.end() && sleepStates[it->second].island >= 0;
  };
  std::map<std::pair<std::string, std::string>, std::vector<Memory>> kept;
  if (s.sleeping)
    for (auto& [key, memory] : remembered)
      if (asleep(key.first) || asleep(key.second)) kept[key] = std::move(memory);
  remembered = std::move(kept);
  for (const Contact& c : contacts) {
    const Body& b = *solids[c.b].body;
    remembered[pairKey(solids, c)].push_back({b.rotation.inverse() * c.rb, c.n,
                                              c.tangentImpulse1 * c.t1 + c.tangentImpulse2 * c.t2,
                                              c.rollingImpulse1 * c.t1 + c.rollingImpulse2 * c.t2, c.normalImpulse});
  }

  for (int i = 0; i < n; ++i)                                // 5. positions
    if (!s.bodies[i].fixed && !s.bodies[i].removed && !s.bodies[i].soft && island[i] < 0 && bonds.clusterOf(i) < 0)
      integratePosition(solids[i], dt);
  for (int c = 0; c < clusters; ++c)
    if (clusterAwake(c)) integratePosition(Solid(bonds.proxy(c), bonds.proxy(c), &pushes[n + 1 + c]), dt);
  bonds.placeParts(s);

  if (s.sleeping) {  // 6. islands that stayed still fall asleep
    std::vector<std::pair<int, int>> links;
    for (const Contact& c : contacts) links.emplace_back(c.a, c.b);
    for (int c = 0; c < clusters; ++c)  // a cluster sleeps and wakes as a whole
      for (int i : bonds.members(c)) links.emplace_back(bonds.members(c).front(), i);
    updateSleep(s, links, island, dt);
    for (int c = 0; c < clusters; ++c)
      if (sleepStates[bonds.members(c).front()].island >= 0) bonds.proxy(c).velocity.setZero(), bonds.proxy(c).angular_velocity.setZero();
  }
}

// Wake every body of a sleeping island.
void RigidBodySolver::wakeIsland(int id) {
  for (SleepState& z : sleepStates)
    if (z.island == id) z.island = -1, z.stillTime = 0;
}

// Sleep states are kept per body index; when bodies were added or removed, they follow the ids.
void RigidBodySolver::matchSleepStates(const Scene& s) {
  bool same = sleepStates.size() == s.bodies.size();
  for (size_t i = 0; same && i < s.bodies.size(); ++i) same = sleepStates[i].id == s.bodies[i].id;
  if (same) return;
  std::vector<SleepState> old = std::move(sleepStates);
  sleepStates.assign(s.bodies.size(), SleepState());
  for (size_t i = 0; i < s.bodies.size(); ++i) {
    auto it = sleepIndex.find(s.bodies[i].id);
    if (it != sleepIndex.end() && it->second < int(old.size())) sleepStates[i] = old[it->second];
    sleepStates[i].id = s.bodies[i].id;
  }
  sleepIndex.clear();
  for (size_t i = 0; i < s.bodies.size(); ++i) sleepIndex[s.bodies[i].id] = int(i);
}

// Islands (Box2D): bodies connected by contacts, the ground and fixed bodies do not connect.
// A body slower than kSleepSpeed / kSleepSpin collects still time; when every body of an island
// has been still for kTimeToSleep, the whole island falls asleep (velocities set to zero).
void RigidBodySolver::updateSleep(Scene& s, const std::vector<std::pair<int, int>>& links, const std::vector<int>& island,
                                  double dt) {
  const int n = int(s.bodies.size());
  std::vector<int> parent(n);
  for (int i = 0; i < n; ++i) parent[i] = i;
  auto root = [&](int i) {
    while (parent[i] != i) i = parent[i] = parent[parent[i]];
    return i;
  };
  for (auto [a, b] : links)
    if (a < n && b < n && !s.bodies[a].fixed && !s.bodies[b].fixed) parent[root(a)] = root(b);

  std::vector<double> islandStill(n, 1e300);
  for (int i = 0; i < n; ++i) {
    Body& b = s.bodies[i];
    if (b.fixed || b.removed || b.soft || island[i] >= 0) continue;
    SleepState& z = sleepStates[i];
    bool still = b.velocity.norm() < kSleepSpeed && b.angular_velocity.norm() < kSleepSpin;
    z.stillTime = still ? z.stillTime + dt : 0;
    islandStill[root(i)] = std::min(islandStill[root(i)], z.stillTime);
  }
  std::vector<int> label(n, -1);
  for (int i = 0; i < n; ++i) {
    Body& b = s.bodies[i];
    if (b.fixed || b.removed || b.soft || island[i] >= 0 || islandStill[root(i)] < kTimeToSleep) continue;
    if (label[root(i)] < 0) label[root(i)] = nextIsland++;
    b.velocity.setZero();
    b.angular_velocity.setZero();
    SleepState& z = sleepStates[i];
    z.island = label[root(i)];
    z.position = b.position, z.rotation = b.rotation, z.radius = b.radius, z.size = b.size;
  }
}

bool RigidBodySolver::isAsleep(const std::string& id) const {
  auto it = sleepIndex.find(id);
  return it != sleepIndex.end() && it->second < int(sleepStates.size()) && sleepStates[it->second].island >= 0;
}
}
