#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/SprayKernels.hpp"
#ifdef FFT_CUDA
#include "fft/solvers/FluidGpu.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <unordered_set>
namespace fft {
using namespace pbf;

namespace {
F3 toF3(const Vec3& v) { return {float(v.x()), float(v.y()), float(v.z())}; }
Vec3 toVec3(F3 v) { return {v.x, v.y, v.z}; }
Vec3 toVec3(const long long* fixed) { return Vec3(fixed[0], fixed[1], fixed[2]) / kFixedScale; }
Box toBox(const SolidBox& b) { return {toF3(b.min), toF3(b.max)}; }

// Runs body(i) for i = 0 .. n-1 on all CPU cores.
template <class Body>
void parallelFor(int n, Body body) {
#pragma omp parallel for
  for (int i = 0; i < n; ++i) body(i);
}

uint32_t nextPowerOfTwo(size_t n) {
  uint32_t size = 1;
  while (size < n) size <<= 1;
  return size;
}

// n nearly evenly spread points on a sphere of radius r (Fibonacci / golden-angle spiral).
std::vector<Vec3> fibonacciSphere(double r, int n) {
  const double goldenAngle = M_PI * (3 - std::sqrt(5.0));
  std::vector<Vec3> points;
  for (int i = 0; i < n; ++i) {
    double z = 1 - (2 * i + 1.0) / n, ring = std::sqrt(1 - z * z), angle = i * goldenAngle;
    points.push_back(r * Vec3(ring * std::cos(angle), ring * std::sin(angle), z));
  }
  return points;
}

// The body's state at the start of the fluid step, as the kernels use it.
RigidBody toRigidBody(const Body& body) {
  RigidBody r{};
  r.centre = toF3(body.position);
  r.rotation = {float(body.rotation.w()), float(body.rotation.x()), float(body.rotation.y()), float(body.rotation.z())};
  r.inverseMass = float(body.inverseMass());
  Eigen::Matrix3d inverseInertia = body.inverseInertia();
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) r.inverseInertia[3 * row + col] = float(inverseInertia(row, col));
  r.radius = float(body.radius);
  r.box = body.shape == "box";
  r.halfSize = toF3(body.size / 2);
  return r;
}
}  // namespace

#ifdef FFT_CUDA
bool FluidSolver::gpuAvailable() { return FluidGpu::available(); }
#else
class FluidGpu {};  // CPU-only build: no GPU backend
bool FluidSolver::gpuAvailable() { return false; }
#endif

// ---------------------------------------------------------------- setup

FluidSolver::FluidSolver(FluidMaterial m, Device device) : material(m), onDevice(device) {
  if (device == Device::Gpu && !gpuAvailable()) throw std::runtime_error("No CUDA GPU available for the fluid solver");
  h = material.smoothing_radius;
  spacing = h / 2;
  mass = 0;  // set below; params() only needs h for the kernel sum

  // Mass per particle: sum the kernel over a perfect lattice with the rest spacing, so a
  // particle surrounded by water on all sides has exactly the rest density.
  Params c = params(1, Vec3::Zero());
  double kernelSum = 0;
  int reach = int(std::ceil(h / spacing));
  for (int i = -reach; i <= reach; ++i)
    for (int j = -reach; j <= reach; ++j)
      for (int k = -reach; k <= reach; ++k) kernelSum += poly6(c, float((i * i + j * j + k * k) * spacing * spacing));
  mass = material.rest_density / kernelSum;

  // Exposed area: on a perfect lattice filling z <= 0, sum V |grad c| over one column of
  // particles below the flat surface (each column stands for spacing^2 of surface). Scaling by
  // its inverse makes the sum over a surface equal its area at every resolution.
  c = params(1, Vec3::Zero());
  double column = 0, volume = mass / material.rest_density;
  for (int depth = 0; depth <= 2 * reach; ++depth) {
    F3 g = {0, 0, 0}, xi = {0, 0, -float(depth * spacing)};
    for (int i = -reach; i <= reach; ++i)
      for (int j = -reach; j <= reach; ++j)
        for (int k = -depth - reach; k <= 0; ++k) {
          F3 xj = {float(i * spacing), float(j * spacing), float(k * spacing)};
          g += float(volume) * spikyGradient(c, xi - xj);
        }
    double length = std::sqrt(dot(g, g));
    if (length * h >= kSurfaceThreshold) column += volume * length;
  }
  areaScale = column > 0 ? spacing * spacing / column : 1;
}

void FluidSolver::addFreeSlots(size_t count) {
  for (size_t k = 0; k < count; ++k) {
    addParticle(Vec3(0, 0, -1e6));
    state.back() = kFree;
  }
}

void FluidSolver::addParcel(const Vec3& position, const Vec3& velocity, double parcelMass, double dropletDiameter) {
  addParticle(position, velocity);
  state.back() = kSpray;
  particleMasses.back() = float(parcelMass);
  diameter.back() = float(dropletDiameter);
}

bool FluidSolver::isMist(size_t i) const {
  if (state[i] != kSpray) return false;
  double d = diameters()[i];
  return material.rest_density * d * d / (18 * spray.airViscosity) < spray.mistTime;
}

const std::vector<float>& FluidSolver::masses() const {
  downloadIfNeeded();
  return particleMasses;
}
const std::vector<float>& FluidSolver::diameters() const {
  downloadIfNeeded();
  return diameter;
}
const std::vector<float>& FluidSolver::impactSpeeds() const {
  downloadIfNeeded();
  return impact;
}
const std::vector<float>& FluidSolver::exposedAreas() const {
  downloadIfNeeded();
  return area;
}
const std::vector<pbf::F3>& FluidSolver::tensionAccelerations() const {
  downloadIfNeeded();
  return tension;
}
const std::vector<float>& FluidSolver::reservoirs() const {
  downloadIfNeeded();
  return energy;
}

double FluidSolver::maxDropletDiameter(double g) const {
  if (spray.maxDiameter > 0) return spray.maxDiameter;
  double buoyant = (material.rest_density - spray.airDensity) * g;
  if (!(buoyant > 0)) return 1e30;
  constexpr double dragOfLargestDrop = 1;  // C_D of a flattened drop near d_max (8 mm at 9.2 m/s)
  double capillaryLength = std::sqrt(spray.surfaceTension / buoyant);
  return capillaryLength * std::sqrt(.75 * spray.weberCritical * dragOfLargestDrop);
}

FluidSolver::SprayStats FluidSolver::sprayStats() const {
  downloadIfNeeded();
  SprayStats s;
  double d3 = 0, d2 = 0;
  for (size_t i = 0; i < size(); ++i) {
    double m = particleMasses[i], d = diameter[i];
    if (state[i] == kFree) ++s.free;
    if (state[i] == kParked || state[i] == kJustDrained) s.drainedMass += m;
    if (state[i] != kActive && state[i] != kSpray) continue;
    s.momentum += m * velocityCache[i];
    s.reservoir += energy[i];
    if (state[i] == kActive) {
      s.liquidMass += m, ++s.liquid;
      continue;
    }
    double count = m / (material.rest_density * M_PI / 6 * d * d * d);
    s.sprayArea += count * M_PI * d * d;
    d3 += count * d * d * d, d2 += count * d * d;
    if (isMist(i)) s.mistMass += m, ++s.mist;
    else s.dropletMass += m, ++s.droplets;
  }
  s.sauterDiameter = d2 > 0 ? d3 / d2 : 0;
  s.newParcels = newParcels;
  return s;
}

FluidSolver::~FluidSolver() = default;

void FluidSolver::addParticle(const Vec3& position, const Vec3& velocity) {
  syncFromGpu();  // keep the latest state before the arrays grow
  x.push_back(toF3(position));
  v.push_back(toF3(velocity));
  p.push_back(toF3(position));
  dp.push_back({0, 0, 0});
  vNew.push_back(toF3(velocity));
  lambda.push_back(0);
  density.push_back(float(material.rest_density));
  state.push_back(kActive);
  particleMasses.push_back(float(mass));
  diameter.push_back(float(std::cbrt(6 * mass / (M_PI * material.rest_density))));
  energy.push_back(0);
  area.push_back(0);
  impact.push_back(0);
  denseTime.push_back(0);
  normal.push_back({0, 0, 0});
  tension.push_back({0, 0, 0});
  partner.push_back(-1);
  for (int k = 0; k < 4; ++k) deposit.push_back(0);
  tableSize = 0;  // grid must be resized
  markHostChanged();
}

void FluidSolver::setHeightfield(const std::vector<float>& heights, int width, double origin, double cell) {
  if (width < 2 || heights.size() != size_t(width)*width || !(cell > 0) || tableSize)
    throw std::invalid_argument("Expected a square terrain grid before the first fluid step");
  terrain = heights;
  terrainWidth = width;
  terrainOrigin = float(origin);
  terrainCell = float(cell);
}

void FluidSolver::addSolid(const SolidBox& box) {
  if (int(solidBoxes.size()) >= kMaxSolids) throw std::runtime_error("Too many solid boxes for the fluid solver");
  solidBoxes.push_back(box);
  rebuildBoundary();
  tableSize = 0;
}

void FluidSolver::setDrain(const SolidBox& region) {
  hasDrain = true;
  drain = region;
}

// The sphere is sampled like the walls: two shells of body particles, half and one and a
// half spacings inside its surface, each with about one particle per spacing^2 of area.
// A body particle stands for (shell area / count) * spacing of volume, so its weight is the
// water mass scaled by that volume over the rest volume spacing^3.
// A box gets the same two layers under each of its six faces, one particle per spacing^2 of
// face; a box thinner than a spacing along an axis gets one layer in its middle plane instead,
// weighted by its thickness.
size_t FluidSolver::addBody(const Body& body) {
  if (body.shape != "sphere" && body.shape != "box")
    throw std::runtime_error("Fluid coupling supports spheres and boxes (body " + body.id + ")");
  if (int(rigid.size()) >= kMaxBodies) throw std::runtime_error("Too many rigid bodies for the fluid solver");
  syncFromGpu();
  int owner = int(rigid.size());
  auto add = [&](const Vec3& point, double weight) {
    bodyLocal.push_back(toF3(point));
    bodyOwner.push_back(owner);
    bodyWeight.push_back(float(weight));
    bodyReach.push_back(1);
  };
  if (body.shape == "box") {
    // Like the basin's wall particles: a regular lattice inside the box (about one spacing
    // apart, cells exactly tiling the box), kept where it is within two spacings of the
    // surface; each particle stands for its cell's volume. No overlaps or gaps at the edges
    // (face layers that overlapped there gave a held box +43% buoyancy, shrunk faces -21%), and
    // a box thinner than a spacing gets one layer weighted by its thickness.
    Vec3 half = body.size / 2;
    int n[3];
    double cell[3];
    for (int a = 0; a < 3; ++a) n[a] = std::max(1, int(std::lround(2 * half[a] / spacing))), cell[a] = 2 * half[a] / n[a];
    double weight = mass * cell[0] * cell[1] * cell[2] / (spacing * spacing * spacing);
    for (int i = 0; i < n[0]; ++i)
      for (int j = 0; j < n[1]; ++j)
        for (int k = 0; k < n[2]; ++k) {
          Vec3 point(-half.x() + (i + .5) * cell[0], -half.y() + (j + .5) * cell[1], -half.z() + (k + .5) * cell[2]);
          double depth = (half - point.cwiseAbs()).minCoeff();  // distance to the nearest face
          if (depth < 2 * spacing) add(point, weight);
        }
  } else if (body.radius < .75 * spacing) {
    // Smaller than its outer shell would need (a bitten fruit): one particle at the centre,
    // weighted by the sphere's volume. The keep-out test still uses the true radius.
    add(Vec3::Zero(), mass * (4.0 / 3 * M_PI * std::pow(body.radius, 3)) / (spacing * spacing * spacing));
  }
  for (double shell : {body.radius - spacing / 2, body.radius - 1.5 * spacing}) {
    if (body.shape == "box") break;
    if (shell < spacing / 4) continue;
    double area = 4 * M_PI * shell * shell;
    int count = std::max(1, int(std::lround(area / (spacing * spacing))));
    double weight = mass * (area / count) / (spacing * spacing);
    for (const Vec3& point : fibonacciSphere(shell, count)) add(point, weight);
  }
  rigid.push_back(toRigidBody(body));
  force.push_back(Vec3::Zero());
  torque.push_back(Vec3::Zero());
  tableSize = 0;  // grid and GPU buffers must be rebuilt
  markHostChanged();
  return size_t(owner);
}

void FluidSolver::keepBodyParticles(const std::function<bool(size_t)>& keep) {
  syncFromGpu();
  std::vector<pbf::F3> local;
  std::vector<int> owner;
  std::vector<float> weight, reach;
  std::vector<int> moved(bodyLocal.size(), -1);  // old index -> new index
  for (size_t k = 0; k < bodyLocal.size(); ++k) {
    if (!keep(k)) continue;
    moved[k] = int(local.size());
    local.push_back(bodyLocal[k]), owner.push_back(bodyOwner[k]), weight.push_back(bodyWeight[k]), reach.push_back(bodyReach[k]);
  }
  std::vector<Embedding> kept;
  for (Embedding e : embedded)
    if (moved[e.particle] >= 0) e.particle = moved[e.particle], kept.push_back(e);
  embedded = std::move(kept);
  bodyLocal = std::move(local), bodyOwner = std::move(owner), bodyWeight = std::move(weight), bodyReach = std::move(reach);
  tableSize = 0;  // grid and GPU buffers must be rebuilt
  markHostChanged();
}

void FluidSolver::clearRigidBodies() {
  if (rigid.empty()) return;
  keepBodyParticles([&](size_t k) { return bodyOwner[k] == kDeformable; });
  rigid.clear(), force.clear(), torque.clear();
}

void FluidSolver::scaleDeformable(size_t d, double factor) {
  for (const Embedding& e : embedded)
    if (size_t(e.deformable) == d) bodyWeight[e.particle] *= float(factor * factor), bodyReach[e.particle] *= float(factor);
  tableSize = 0;  // the weights live on the GPU too
  markHostChanged();
}

void FluidSolver::removeDeformable(size_t d) {
  std::vector<char> drop(bodyLocal.size(), 0);
  for (const Embedding& e : embedded)
    if (size_t(e.deformable) == d) drop[e.particle] = 1;
  keepBodyParticles([&](size_t k) { return !drop[k]; });
  for (Embedding& e : embedded)
    if (size_t(e.deformable) > d) --e.deformable;
  deformableVertexCount.erase(deformableVertexCount.begin() + long(d));
  deformableForces.erase(deformableForces.begin() + long(d));
}

// Deformable body particles: each surface triangle of the rest mesh gets about
// tuning.deformableSampling^2 particles per spacing^2 in two layers, half and one and a half spacings inside the surface (like the
// rigid spheres' two shells). Each particle is embedded in the tet that contains it (rest
// configuration) with barycentric weights; it then follows the deformed mesh. Its weight is
// the water mass for its share of the layer volume (area per particle * spacing).
size_t FluidSolver::addDeformable(const DeformableBody& body) {
  syncFromGpu();
  const TetMesh& mesh = body.mesh();
  int owner = int(deformableForces.size());
  auto locate = [&](const Vec3& point, int& tet, Eigen::Vector4d& weight) {
    for (size_t t = 0; t < mesh.tets.size(); ++t) {
      Vec3 local = body.restInverse(t) * (point - mesh.vertices[mesh.tets[t][0]]);
      weight << 1 - local.sum(), local.x(), local.y(), local.z();
      if (weight.minCoeff() >= -1e-9) {
        tet = int(t);
        return true;
      }
    }
    return false;
  };
  size_t before = embedded.size();
  for (const auto& f : mesh.surface) {
    const Vec3 &a = mesh.vertices[f[0]], &b = mesh.vertices[f[1]], &c = mesh.vertices[f[2]];
    Vec3 normal = (b - a).cross(c - a);
    double area = normal.norm() / 2;
    normal.normalize();
    // m x m sub-triangles, one particle at each one's centroid (m^2 ~ k^2 area / spacing^2).
    int m = std::max(1, int(std::lround(tuning.deformableSampling * std::sqrt(area) / spacing)));
    std::vector<Vec3> points;
    for (int i = 0; i < m; ++i)
      for (int j = 0; j < m - i; ++j) {
        points.push_back(a + (i + 1.0 / 3) / m * (b - a) + (j + 1.0 / 3) / m * (c - a));
        if (i + j < m - 1) points.push_back(a + (i + 2.0 / 3) / m * (b - a) + (j + 2.0 / 3) / m * (c - a));
      }
    float weight = float(mass * (area / points.size()) / (spacing * spacing));
    for (double depth : {spacing / 2, 1.5 * spacing})
      for (const Vec3& point : points) {
        Embedding e{owner, -1, int(bodyLocal.size()), Eigen::Vector4d::Zero()};
        if (!locate(point - depth * normal, e.tet, e.weight)) continue;  // thinner than the layer
        embedded.push_back(e);
        bodyLocal.push_back({0, 0, 0});  // unused: the host places deformable particles
        bodyOwner.push_back(kDeformable);
        bodyWeight.push_back(weight);
        bodyReach.push_back(1);
      }
  }
  if (embedded.size() == before) throw std::runtime_error("Deformable body is too small for the fluid particles");
  deformableVertexCount.push_back(body.x.size());
  deformableForces.push_back(std::vector<Vec3>(body.x.size(), Vec3::Zero()));
  tableSize = 0;  // grid and GPU buffers must be rebuilt
  markHostChanged();
  return size_t(owner);
}

Vec3 FluidSolver::deformableForce(size_t d) const {
  Vec3 sum = Vec3::Zero();
  for (const Vec3& f : deformableForces[d]) sum += f;
  return sum;
}

std::vector<Vec3> FluidSolver::deformableParticles() const {
  std::vector<Vec3> points;
  if (bodyX.size() != bodyLocal.size()) return points;  // not placed yet (before the first step)
  for (const Embedding& e : embedded) points.push_back(toVec3(bodyX[e.particle]));
  return points;
}

// All constants one step needs, in the float form the kernels use.
double FluidSolver::cohesionFactor(double dt) const {
  double automatic = tuning.cohesionExponent > 0 ? std::pow(std::min(1.0, dt / tuning.cohesionReferenceTimestep), tuning.cohesionExponent) : 1.0;
  return tuning.cohesion * automatic;
}

Params FluidSolver::params(double dt, const Vec3& gravity) const {
  Params c{};
  c.h = float(h);
  c.h2 = float(h * h);
  c.poly6Factor = float(315.0 / (64.0 * M_PI * std::pow(h, 9)));
  c.spikyFactor = float(-45.0 / (M_PI * std::pow(h, 6)));
  c.radius = float(spacing / 2);
  c.mass = float(mass);
  c.restDensity = float(material.rest_density);
  c.relaxation = float(tuning.relaxation);
  c.tensileStrength = float(tuning.tensileStrength);
  double dq = tuning.tensileDistance * h;
  c.tensileReference = poly6(c, float(dq * dq));
  c.tensileExponent = tuning.tensileExponent;
  c.bodyCoupling = float(tuning.bodyCoupling);
  c.viscosity = float(material.viscosity);
  c.gravity = toF3(gravity);
  c.dt = float(dt);
  c.heightfield = terrain.empty() ? nullptr : terrain.data();
  c.terrainWidth = terrainWidth;
  c.terrainOrigin = terrainOrigin;
  c.terrainCell = terrainCell;
  c.groundZ = float(groundZ);
  c.solidCount = int(solidBoxes.size());
  for (size_t s = 0; s < solidBoxes.size(); ++s) c.solids[s] = toBox(solidBoxes[s]);
  c.hasDrain = hasDrain;
  c.drain = toBox(drain);
  drainBudgetLeft = drainBudget;
  c.drainBudget = drainBudget >= 0 ? &drainBudgetLeft : nullptr;
  c.groundFriction = float(tuning.groundFriction);
  c.cohesion = float(cohesionFactor(dt));
  c.hasKeepRegion = removeBeyond >= 0 && !solidBoxes.empty();
  c.keepRegion = {};
  if (c.hasKeepRegion) {
    SolidBox region = solidBoxes.front();
    for (const SolidBox& s : solidBoxes) region.min = region.min.cwiseMin(s.min), region.max = region.max.cwiseMax(s.max);
    region.min -= Vec3::Constant(removeBeyond), region.max += Vec3::Constant(removeBeyond);
    c.keepRegion = toBox(region);  // only its x-y extent is used
  }
  c.tableSize = tableSize;
  c.spray = spray.enabled;
  c.firstIteration = 1;
  c.stepIndex = stepIndex;
  c.airDensity = float(spray.airDensity);
  c.airViscosity = float(spray.airViscosity);
  c.waterViscosity = float(spray.waterViscosity);
  c.surfaceTension = float(spray.surfaceTension);
  c.maxCurvature = spray.curvatureBound > 0 ? float(spray.curvatureBound / h) : 1e30f;
  c.airVelocity = toF3(spray.airVelocity);
  c.areaScale = float(areaScale);
  c.aeroEfficiency = float(spray.aeroEfficiency);
  c.collisionEfficiency = float(spray.collisionEfficiency);
  c.relaxTime = float(spray.relaxTime);
  c.weberCritical = float(spray.weberCritical);
  c.splashCritical = float(spray.splashCritical);
  c.splitDensity = float(spray.splitDensity);
  c.splitExposure = float(spray.splitExposure);
  c.contactDensity = float(spray.contactDensity);
  c.mergeDensity = float(spray.mergeDensity);
  c.mergeEnergy = float(spray.mergeEnergy);
  c.mergeTime = float(spray.mergeTime);
  c.minParcelMass = float(spray.minParcelFraction * mass);
  c.minDiameter = float(spray.minDiameter);
  c.maxDiameter = float(maxDropletDiameter(gravity.norm()));
  c.maxShed = float(spray.maxShed);
  c.ejectFraction = float(spray.ejectFraction);
  c.restitution = float(spray.restitution);
  c.coalescenceEfficiency = float(spray.coalescenceEfficiency);
  c.mergeDistance = float(spray.mergeDistance * spacing);
  c.maxChildren = spray.maxChildren;
  c.freeList = nullptr;
  c.freeCount = 0;
  c.freeTaken = nullptr;
  if (spray.ledger && ledgerSums.empty()) ledgerSums.assign(kLedgerSize, 0);
  c.ledger = spray.enabled && spray.ledger ? ledgerSums.data() : nullptr;
  return c;
}

Water FluidSolver::hostWater() const {
  return {int(size()),       x.data(),          v.data(),
          p.data(),          dp.data(),         vNew.data(),
          lambda.data(),     density.data(),    state.data(),
          bucket.data(),     sorted.data(),     bucketStart.data(),
          bucketEnd.data(),  neighbourCount.data(), neighbours.data(),
          wallCount.data(),  walls.data(),      bodyNeighbourCount.data(),
          bodyNeighbours.data(), particleMasses.data(), diameter.data(),
          energy.data(),     area.data(),       impact.data(),
          normal.data(),     tension.data(),    denseTime.data(),
          partner.data(),    deposit.data()};
}

Wall FluidSolver::hostWall() const {
  return {int(wallX.size()), wallX.data(), wallBucketStart.data(), wallBucketEnd.data()};
}

Bodies FluidSolver::hostBodies() const {
  return {int(rigid.size()),      rigid.data(),       int(bodyLocal.size()),  bodyLocal.data(),
          bodyOwner.data(),       bodyWeight.data(),  bodyReach.data(),       bodyX.data(),           bodyReaction.data(),
          bodyBucket.data(),      bodySorted.data(),  bodyBucketStart.data(), bodyBucketEnd.data()};
}

// Bucket table with about twice as many buckets as particles, the per-particle arrays, and
// the wall particles sorted into the same buckets (they never move, so this is done once).
void FluidSolver::prepareGrid() {
  tableSize = nextPowerOfTwo(std::max<size_t>(2 * (size() + wallPositions.size() + bodyLocal.size()), 1024));
  size_t n = size();
  bucket.assign(n, kNoBucket);
  sorted.assign(n, 0);
  bucketStart.assign(tableSize, -1);
  bucketEnd.assign(tableSize, -1);
  neighbourCount.assign(n, 0);
  wallCount.assign(n, 0);
  bodyNeighbourCount.assign(n, 0);
  neighbours.assign(n * kMaxNeighbours, 0);
  walls.assign(n * kMaxNeighbours, 0);
  bodyNeighbours.assign(n * kMaxNeighbours, 0);

  size_t bodyParticleCount = bodyLocal.size();
  bodyX.assign(bodyParticleCount, {0, 0, 0});
  bodyReaction.assign(3 * bodyParticleCount, 0);
  bodyBucket.assign(bodyParticleCount, kNoBucket);
  bodySorted.assign(bodyParticleCount, 0);
  bodyBucketStart.assign(tableSize, -1);
  bodyBucketEnd.assign(tableSize, -1);

  Params c = params(1, Vec3::Zero());
  std::vector<std::pair<uint32_t, F3>> keyed;
  for (const Vec3& w : wallPositions) keyed.push_back({bucketOf(c, cellOf(c, toF3(w))), toF3(w)});
  std::sort(keyed.begin(), keyed.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  wallX.clear();
  wallBucketStart.assign(tableSize, -1);
  wallBucketEnd.assign(tableSize, -1);
  for (size_t k = 0; k < keyed.size(); ++k) {
    wallX.push_back(keyed[k].second);
    uint32_t b = keyed[k].first;
    if (k == 0 || keyed[k - 1].first != b) wallBucketStart[b] = int(k);
    wallBucketEnd[b] = int(k + 1);
  }
}

// ---------------------------------------------------------------- one step

void FluidSolver::step(double dt, const Vec3& gravity) {
  std::vector<Body> none;
  step(dt, gravity, none);
}

void FluidSolver::step(double dt, const Vec3& gravity, std::vector<Body>& bodies) { step(dt, gravity, bodies, {}); }

void FluidSolver::step(double dt, const Vec3& gravity, std::vector<Body>& bodies,
                       const std::vector<DeformableBody*>& deformables) {
  if (bodies.size() != rigid.size())
    throw std::runtime_error("FluidSolver::step needs the " + std::to_string(rigid.size()) + " bodies added with addBody");
  if (deformables.size() != deformableForces.size())
    throw std::runtime_error("FluidSolver::step needs the " + std::to_string(deformableForces.size()) +
                             " deformable bodies added with addDeformable");
  for (size_t d = 0; d < deformables.size(); ++d)
    if (deformables[d]->x.size() != deformableVertexCount[d])
      throw std::runtime_error("FluidSolver::step: a deformable body's mesh changed after addDeformable");
  if (size() == 0) return;
  if (tableSize == 0) {
    syncFromGpu();
    prepareGrid();
#ifdef FFT_CUDA
    if (onDevice == Device::Gpu) {
      if (!gpu) gpu = std::make_unique<FluidGpu>();
      gpu->upload(hostWater(), hostWall(), hostBodies(), tableSize, terrain);
    }
#endif
  }
  for (size_t b = 0; b < bodies.size(); ++b) rigid[b] = toRigidBody(bodies[b]);  // predicted pose
  // Deformable particles at the deformed mesh (after the FEM step and its contacts).
  for (const Embedding& e : embedded) {
    const DeformableBody& body = *deformables[e.deformable];
    const auto& tet = body.mesh().tets[e.tet];
    Vec3 point = Vec3::Zero();
    for (int i = 0; i < 4; ++i) point += e.weight[i] * body.x[tet[i]];
    bodyX[e.particle] = toF3(point);
  }
  std::fill(bodyReaction.begin(), bodyReaction.end(), 0);
  Params c = params(dt, gravity);
#ifdef FFT_CUDA
  if (onDevice == Device::Gpu) {
    bool withDeformables = !embedded.empty();
    gpu->step(c, material.iterations, rigid.data(), int(rigid.size()), withDeformables ? bodyX.data() : nullptr,
              withDeformables ? bodyReaction.data() : nullptr);
    gpu->downloadState(state.data());  // only the states: the host must see drained particles
    if (c.spray) newParcels += size_t(gpu->slotsTaken());
  } else
#endif
  {
    stepCpu(c);
    if (c.spray) newParcels += std::min(size_t(freeTaken), freeSlots.size());
  }

  // The water's corrections become the bodies' position and velocity changes (in double, so
  // the bodies' own state does not lose precision), and the reaction sums become forces.
  for (size_t b = 0; b < bodies.size(); ++b) {
    const RigidBody& r = rigid[b];
    Body& body = bodies[b];
    Vec3 moved = toVec3(r.moved), turned = toVec3(r.turned);
    body.position += moved;
    body.velocity += moved / dt;
    double angle = turned.norm();
    if (angle > 1e-12) body.rotation = (Eigen::Quaterniond(Eigen::AngleAxisd(angle, turned / angle)) * body.rotation).normalized();
    body.angular_velocity += turned / dt;
    force[b] = toVec3(r.reaction) / (dt * dt);  // kg m per step -> N
    torque[b] = toVec3(r.reaction + 3) / (dt * dt);
  }
  applyDeformableReactions(dt, deformables);
  parkDrainedParticles();
  ++stepIndex;
  markHostChanged();
}

// The reaction of each deformable particle (kg m per step) goes to its tet's vertices with
// the embedding weights: force = reaction / dt^2. Like the rigid bodies, the vertices then
// move by force dt^2 / m and change velocity by force dt / m (times the coupling share).
void FluidSolver::applyDeformableReactions(double dt, const std::vector<DeformableBody*>& deformables) {
  for (auto& forces : deformableForces) std::fill(forces.begin(), forces.end(), Vec3::Zero());
  for (const Embedding& e : embedded) {
    const auto& tet = deformables[e.deformable]->mesh().tets[e.tet];
    Vec3 f = toVec3(&bodyReaction[3 * e.particle]) / (dt * dt);
    for (int i = 0; i < 4; ++i) deformableForces[e.deformable][tet[i]] += e.weight[i] * f;
  }
  for (size_t d = 0; d < deformables.size(); ++d) {
    DeformableBody& body = *deformables[d];
    for (size_t i = 0; i < body.x.size(); ++i) {
      Vec3 dv = tuning.bodyCoupling * dt / body.masses()[i] * deformableForces[d][i];
      body.v[i] += dv;
      body.x[i] += dt * dv;
    }
  }
}

// Copies the particles from the GPU into the host arrays (does nothing on the CPU).
void FluidSolver::syncFromGpu() const {
#ifdef FFT_CUDA
  if (gpu && gpu->hasData()) gpu->downloadParticles(hostWater());
#endif
}

// Body particles at the bodies' current pose, sorted into the grid (they move every step).
void FluidSolver::sortBodyParticles(const Params& c) {
  Bodies b = hostBodies();
  int n = b.particleCount;
  parallelFor(n, [&](int k) { placeBodyParticle(k, b); });
  parallelFor(n, [&](int k) { computeBodyBucket(k, b, c); });
  std::sort(bodySorted.begin(), bodySorted.end(), [&](int a, int k) { return bodyBucket[a] < bodyBucket[k]; });
  std::fill(bodyBucketStart.begin(), bodyBucketStart.end(), -1);
  parallelFor(n, [&](int k) { markBucketRange(k, n, b.bucket, b.sorted, b.bucketStart, b.bucketEnd); });
}

// The phases of FluidKernels.hpp, each one a parallel loop over the particles.
void FluidSolver::stepCpu(const Params& constants) {
  Params c = constants;
  Water w = hostWater();
  Wall wall = hostWall();
  Bodies b = hostBodies();
  int n = w.count, nb = b.particleCount;

  sortBodyParticles(c);                                     // 0 body particles at the predicted pose
  parallelFor(n, [&](int i) { predict(i, w, c); });         // 1, 2 gravity, predicted position
  parallelFor(n, [&](int i) { computeBucket(i, w, c); });   // 3 spatial cell keys
  std::sort(sorted.begin(), sorted.end(), [&](int a, int k) { return bucket[a] < bucket[k]; });
  std::fill(bucketStart.begin(), bucketStart.end(), -1);
  parallelFor(n, [&](int k) { findBucketRange(k, w); });    // 4 spatial grid
  parallelFor(n, [&](int i) { findNeighbours(i, w, wall, b, c); });  // 5 neighbour lists

  for (int iteration = 0; iteration < material.iterations; ++iteration) {
    c.firstIteration = iteration == 0;
    parallelFor(n, [&](int i) { computeLambda(i, w, wall, b, c); });      // 6 densities and lambda
    parallelFor(n, [&](int i) { computeCorrection(i, w, wall, b, c); });  // 7 PBF corrections
    parallelFor(n, [&](int i) { applyCorrection(i, w, b, c); });          // 8 basin and body collisions
    if (b.count == 0) continue;
    for (int r = 0; r < b.count; ++r) updateBody(r, b, c);                 // 8a bodies take the reaction
    parallelFor(nb, [&](int k) { placeBodyParticle(k, b); });
    parallelFor(nb, [&](int k) { collideBodyParticle(k, b, c); });        // 8b bodies against the basin
    for (int r = 0; r < b.count; ++r) updateBody(r, b, c);
    parallelFor(nb, [&](int k) { placeBodyParticle(k, b); });
  }

  parallelFor(n, [&](int i) { updateVelocity(i, w, c); });  // 9 velocities
  parallelFor(n, [&](int i) { applyViscosity(i, w, c); });  // 10 XSPH viscosity
  parallelFor(n, [&](int i) { commit(i, w, c); });          // 11 commit, drain
  if (!c.spray) return;

  // Spray phases (SprayKernels.hpp)
  parallelFor(n, [&](int i) { surfaceNormal(i, w, wall, b, c); });  // S1 grad c, exposed area
  parallelFor(n, [&](int i) { surfaceForces(i, w, c); });            // S2 surface tension, compression
  freeSlots.clear();
  for (int i = 0; i < n; ++i)
    if (state[i] == kFree) freeSlots.push_back(i);
  freeTaken = 0;
  c.freeList = freeSlots.data();
  c.freeCount = int(freeSlots.size());
  c.freeTaken = &freeTaken;
  parallelFor(n, [&](int i) { detachLiquid(i, w, c); });             // S3 liquid -> spray
  parallelFor(n, [&](int i) { gatherParcel(i, w, c); });  // S4a neighbourhood of each parcel
  parallelFor(n, [&](int i) { updateParcel(i, w, c); });  // S4b deposit, return, breakup
  parallelFor(n, [&](int i) { choosePartner(i, w, c); }); // S5
  parallelFor(n, [&](int i) { pairUp(i, w, c); });        // S6 merge or coalesce
  parallelFor(n, [&](int i) { takeDeposits(i, w, c); });  // S7 deposits, heavy liquid splits
}

// ---------------------------------------------------------------- drain

void FluidSolver::parkDrainedParticles() {
  for (size_t i = 0; i < size(); ++i)
    if (state[i] == kJustDrained) {
      state[i] = kParked;
      parked.push_back(i);
    }
}

void FluidSolver::respawn(const std::vector<Vec3>& positions, const Vec3& velocity) {
  if (positions.size() > parked.size()) throw std::runtime_error("Not enough drained particles to respawn");
  std::vector<int> slots;
  std::vector<F3> newX, newV;
  for (const Vec3& position : positions) {
    size_t i = parked.back();
    parked.pop_back();
    x[i] = p[i] = toF3(position);
    v[i] = vNew[i] = toF3(velocity);
    state[i] = kActive;
    slots.push_back(int(i));
    newX.push_back(x[i]);
    newV.push_back(v[i]);
  }
#ifdef FFT_CUDA
  if (gpu && gpu->hasData()) gpu->uploadParticles(slots, newX, newV);  // all at once
#endif
  markHostChanged();
}

// ---------------------------------------------------------------- read access

void FluidSolver::downloadIfNeeded() const {
  if (hostCacheValid) return;
  syncFromGpu();
  positionCache.resize(size());
  velocityCache.resize(size());
  densityCache.resize(size());
  for (size_t i = 0; i < size(); ++i) {
    positionCache[i] = toVec3(x[i]);
    velocityCache[i] = toVec3(v[i]);
    densityCache[i] = density[i];
  }
  hostCacheValid = true;
}

const std::vector<Vec3>& FluidSolver::positions() const {
  downloadIfNeeded();
  return positionCache;
}

const std::vector<Vec3>& FluidSolver::velocities() const {
  downloadIfNeeded();
  return velocityCache;
}

const std::vector<double>& FluidSolver::densities() const {
  downloadIfNeeded();
  return densityCache;
}

std::vector<int> FluidSolver::neighboursOf(size_t i) const {
  if (neighbourCount.empty()) return {};
#ifdef FFT_CUDA
  if (gpu && gpu->hasData()) gpu->downloadNeighbours(hostWater());
#endif
  auto first = neighbours.begin() + i * kMaxNeighbours;
  return std::vector<int>(first, first + neighbourCount[i]);
}

// Computed on the host from the bodies' last pose (the GPU keeps its own copy).
std::vector<Vec3> FluidSolver::bodyParticles() const {
  std::vector<Vec3> points;
  for (size_t k = 0; k < bodyLocal.size(); ++k) {
    if (bodyOwner[k] == kDeformable) continue;
    const RigidBody& body = rigid[bodyOwner[k]];
    points.push_back(toVec3(body.centre + rotate(body.rotation, bodyLocal[k])));
  }
  return points;
}

// ---------------------------------------------------------------- wall particles

// The walls are made of immovable water particles: a regular lattice with the rest spacing,
// offset by half a spacing so the first layer lies half a spacing inside the wall surface.
// Water touching the wall (kept half a spacing outside by the collision constraint) is then
// exactly one rest spacing away from it. Only lattice points within two spacings (per axis)
// of open space are kept, so every particle at a wall sees wall particles in its whole kernel.
void FluidSolver::rebuildBoundary() {
  wallPositions.clear();
  std::unordered_set<long long> added;  // lattice points already used (boxes may touch)
  for (const SolidBox& box : solidBoxes) {
    Eigen::Vector3i first = ((box.min / spacing).array() - .5).ceil().cast<int>();
    Eigen::Vector3i last = ((box.max / spacing).array() - .5).floor().cast<int>();
    for (int i = first.x(); i <= last.x(); ++i)
      for (int j = first.y(); j <= last.y(); ++j)
        for (int k = first.z(); k <= last.z(); ++k) {
          Vec3 point = spacing * (Vec3(i, j, k).array() + .5).matrix();
          if (!insideAnySolid(point) || !nearOpenSpace(point)) continue;
          long long key = ((long long)(i + (1 << 20)) << 42) | ((long long)(j + (1 << 20)) << 21) | (k + (1 << 20));
          if (added.insert(key).second) wallPositions.push_back(point);
        }
  }
}

bool FluidSolver::insideAnySolid(const Vec3& point) const {
  for (const SolidBox& box : solidBoxes)
    if ((point.array() > box.min.array()).all() && (point.array() < box.max.array()).all()) return true;
  return false;
}

// True if some lattice point within two spacings (per axis) of the point is outside every solid.
bool FluidSolver::nearOpenSpace(const Vec3& point) const {
  for (int dx = -2; dx <= 2; ++dx)
    for (int dy = -2; dy <= 2; ++dy)
      for (int dz = -2; dz <= 2; ++dz)
        if (!insideAnySolid(point + spacing * Vec3(dx, dy, dz))) return true;
  return false;
}
}
