#pragma once
// Per-particle steps of the Position Based Fluids solver, written once and run both on the
// CPU (one OpenMP loop per phase) and on the GPU (one CUDA kernel per phase).
//
// Jacobi style: every function handles ONE particle i and only reads values that the
// previous phase finished for all particles, so all particles of a phase run in parallel.
// Plain float structs and raw pointers keep the code usable in CUDA device code.
//
// Rigid bodies (two-way coupling): each body is sampled by body particles that move with
// it. They count in the water density like wall particles, and every correction they cause
// on a water particle is given back to the body with the opposite sign (equal and opposite
// momentum). Many water particles add to the same body at once, so these sums use atomic
// adds on 64-bit fixed-point numbers: integer sums do not depend on the order of the adds,
// so a run gives the same result every time.
//
// Deformable bodies (two-way coupling): their body particles are embedded in the tet mesh and
// placed by the host before each step (owner = kDeformable). They count in the density like
// rigid body particles; the reaction of every correction they cause (density constraint and
// collisions) is summed per particle, and the host spreads it over the mesh vertices.
#include <cmath>
#include <cstdint>

#ifdef __CUDACC__
#define FFT_HD __host__ __device__
#else
#define FFT_HD
#endif

namespace fft::pbf {

// ---------------------------------------------------------------- small vector types
struct F3 {
  float x, y, z;
};
FFT_HD inline F3 operator+(F3 a, F3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
FFT_HD inline F3 operator-(F3 a, F3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
FFT_HD inline F3 operator-(F3 a) { return {-a.x, -a.y, -a.z}; }
FFT_HD inline F3 operator*(float s, F3 a) { return {s * a.x, s * a.y, s * a.z}; }
FFT_HD inline F3& operator+=(F3& a, F3 b) { return a = a + b; }
FFT_HD inline float dot(F3 a, F3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
FFT_HD inline F3 cross(F3 a, F3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

// Unit quaternion (w + xi + yj + zk) for body orientations.
struct Quat {
  float w, x, y, z;
};
FFT_HD inline F3 rotate(Quat q, F3 v) {
  F3 u = {q.x, q.y, q.z};
  F3 t = 2.0f * cross(u, v);
  return v + q.w * t + cross(u, t);
}
FFT_HD inline F3 unrotate(Quat q, F3 v) { return rotate({q.w, -q.x, -q.y, -q.z}, v); }  // world -> body frame
// Turns q by the small rotation vector theta: q + 1/2 (0, theta) q, normalised.
FFT_HD inline Quat turn(Quat q, F3 theta) {
  F3 u = {q.x, q.y, q.z};
  F3 du = q.w * theta + cross(theta, u);
  Quat r = {q.w - 0.5f * dot(theta, u), q.x + 0.5f * du.x, q.y + 0.5f * du.y, q.z + 0.5f * du.z};
  float norm = sqrtf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z);
  return {r.w / norm, r.x / norm, r.y / norm, r.z / norm};
}

struct Box {
  F3 min, max;
};
FFT_HD inline bool inside(const Box& b, F3 p) {
  return p.x > b.min.x && p.y > b.min.y && p.z > b.min.z && p.x < b.max.x && p.y < b.max.y && p.z < b.max.z;
}

// ---------------------------------------------------------------- fixed-point atomic sums
// 2^32 units per kg m: resolution 2e-10, range +-2e9. Truncation happens per term, so the
// sum of the same terms is identical whatever order the threads add them in.
constexpr double kFixedScale = 4294967296.0;

FFT_HD inline void atomicAddFixed(long long* sum, float value) {
  long long units = (long long)(double(value) * kFixedScale);
#ifdef __CUDA_ARCH__
  atomicAdd(reinterpret_cast<unsigned long long*>(sum), (unsigned long long)units);  // two's complement
#else
  __atomic_fetch_add(sum, units, __ATOMIC_RELAXED);
#endif
}
FFT_HD inline void atomicAddFixed(long long* sum, F3 v) {
  atomicAddFixed(sum, v.x);
  atomicAddFixed(sum + 1, v.y);
  atomicAddFixed(sum + 2, v.z);
}
FFT_HD inline void atomicAddInt(int* sum, int value) {
#ifdef __CUDA_ARCH__
  atomicAdd(sum, value);
#else
  __atomic_fetch_add(sum, value, __ATOMIC_RELAXED);
#endif
}
FFT_HD inline F3 fromFixed(const long long* sum) {
  return {float(double(sum[0]) / kFixedScale), float(double(sum[1]) / kFixedScale), float(double(sum[2]) / kFixedScale)};
}

// ---------------------------------------------------------------- settings and data
constexpr int kMaxSolids = 32;
constexpr int kMaxBodies = 64;   // rigid bodies coupled at the same time (the caller picks the ones near the water)
constexpr int kMaxNeighbours = 64;       // per particle and per kind (water / wall / body)
constexpr uint32_t kNoBucket = 0xffffffffu;
constexpr int kDeformable = -1;          // owner of body particles that belong to a deformable body

// Particle states
constexpr uint8_t kParked = 0;       // in the drain, waiting to be respawned; not simulated
constexpr uint8_t kActive = 1;       // coherent liquid (PBF)
constexpr uint8_t kJustDrained = 2;  // entered the drain this step; the host parks it
constexpr uint8_t kSpray = 3;        // a parcel of detached droplets (SprayKernels.hpp), not in PBF
constexpr uint8_t kFree = 4;         // an unused slot, taken when a parcel or a heavy liquid particle splits
constexpr uint8_t kJoining = 5;      // spray that becomes liquid at the end of the spray phases

struct Params {
  // kernel radius and kernel constants
  float h, h2, poly6Factor, spikyFactor;
  // particles
  float radius;  // half the rest spacing: collision distance to walls and ground
  float mass, restDensity;
  // PBF tuning
  float relaxation, tensileStrength, tensileReference, viscosity;  // tensileReference = W(delta q)
  int tensileExponent;
  float bodyCoupling;  // 1 = full reaction on rigid bodies; < 1 under-relaxes it
  // world
  F3 gravity;
  float dt, groundZ;
  const float* heightfield;
  int terrainWidth;
  float terrainOrigin, terrainCell;
  int solidCount;
  Box solids[kMaxSolids];
  int hasDrain;
  Box drain;
  int* drainBudget;      // null: no limit; else particles the drain may still take this step
  float cohesion;        // factor on C where water is too thin (C < 0), see FluidSolver::Tuning::cohesion
  float groundFriction;  // mu of water on the ground (0 = frictionless)
  int hasKeepRegion;     // water leaving keepRegion's x-y extent leaves the simulation (like drained)
  Box keepRegion;
  // spatial grid: cells of size h hashed into tableSize buckets (a power of two)
  uint32_t tableSize;

  // Breakup into spray (SprayKernels.hpp; FluidSolver::Spray). spray == 0: plain PBF, and every
  // particle keeps the mass `mass`.
  int spray;
  int firstIteration;  // set by the host for the first PBF iteration (impacts are measured there)
  uint32_t stepIndex;  // seeds the hashed random numbers of coalescence
  float airDensity, airViscosity, waterViscosity, surfaceTension;
  float maxCurvature;  // 1/m: |kappa| of the CSF bound (Spray::curvatureBound / h)
  F3 airVelocity;
  float areaScale;  // exposed area = areaScale |grad c| V (a flat lattice surface gives its true area)
  float aeroEfficiency, collisionEfficiency, relaxTime;  // eta_a, eta_c, t_relax
  float weberCritical, splashCritical;                   // We_crit (air), K_crit = We Oh^-0.4 (impact)
  float splitDensity, splitExposure, mergeDensity, mergeEnergy, mergeTime, contactDensity;
  float maxDiameter;  // d_max: larger droplets split into droplets of this size (no gravity: none)
  float minParcelMass, minDiameter, maxShed, ejectFraction, restitution, coalescenceEfficiency, mergeDistance;
  int maxChildren;  // physical droplets one breakup event may make out of one droplet (N cap)
  int* freeList;    // free slots at the start of the spray phases
  int freeCount;
  int* freeTaken;   // slots handed out so far (atomic)
  double* ledger;   // null, or kLedgerSize running sums (FluidSolver::SprayLedger), see book()
};

// Energy, mass and momentum ledger of the spray model (optional; FluidSolver::SprayLedger).
// Every reservoir change is booked where it happens, so
//   d(sum E_b) = aeroInput + liquidImpactInput + solidImpactInput + splashInput
//                - relaxed - surfaceSpent - kineticSpent - reservoirRemoved
// closes to rounding. Energies in J, masses in kg, impulses in N s.
enum Ledger : int {
  kDragWork,           // kinetic energy the drag took out of the motion relative to the air
  kAeroInput,          // reservoir input from the drag (eta_a)
  kLiquidImpactInput,  // reservoir input from liquid-liquid approach (S2, eta_c)
  kSolidImpactInput,   // reservoir input from parcels hitting solids (S4b, eta_c)
  kSplashInput,        // reservoir input from parcels splashing on the liquid (S4b, eta_c)
  kRelaxed,            // reservoir energy dissipated by relaxation (t_relax)
  kSurfaceSpent,       // new surface paid from the reservoirs
  kKineticSpent,       // relative kinetic energy of children paid from the reservoirs
  kReservoirRemoved,   // reservoir energy that left with deposited, coalesced or lost water
  kSurfaceUncharged,   // new surface of d_max splits (not charged to any reservoir)
  kSurfaceFreed,       // surface removed by coalescence and numerical merging (dissipated)
  kReassignKinetic,    // kinetic energy change from giving detached water the local velocity
  kShedAeroMass,       // liquid -> spray, target size set by the air (We_a)
  kShedImpactMass,     // liquid -> spray, target size set by an impact (K)
  kDetachMass,         // liquid -> spray, whole particles
  kBreakAeroCount,     // parcel breakups whose target was set by the air
  kBreakImpactCount,   // parcel breakups whose target was set by an impact on a solid
  kFloorCount,         // breakups whose target was raised to min_diameter
  kPbfKinetic,         // liquid kinetic energy change by the PBF constraints, solids and XSPH (< 0: removed)
  kPbfLoss,            // the same, summed over the particles that lost energy only (> 0)
  kDragImpulse,        // 3 entries: drag on the water
  kBodyImpulse = kDragImpulse + 3,  // 3 entries: gravity and buoyancy
  kLedgerSize = kBodyImpulse + 3
};
FFT_HD inline void book(const Params& c, int entry, double value) {
  if (!c.ledger) return;
#ifdef __CUDA_ARCH__
  atomicAdd(c.ledger + entry, value);
#else
  unsigned long long* bits = reinterpret_cast<unsigned long long*>(c.ledger + entry);
  unsigned long long old = __atomic_load_n(bits, __ATOMIC_RELAXED), next;
  do {
    double sum;
    __builtin_memcpy(&sum, &old, sizeof sum);
    sum += value;
    __builtin_memcpy(&next, &sum, sizeof sum);
  } while (!__atomic_compare_exchange_n(bits, &old, next, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED));
#endif
}
FFT_HD inline void book(const Params& c, int entry, F3 value) {
  book(c, entry, double(value.x)), book(c, entry + 1, double(value.y)), book(c, entry + 2, double(value.z));
}

// Water particle arrays (host or device memory). Index i = particle.
struct Water {
  int count;
  F3 *x, *v, *p, *dp, *vNew;  // position, velocity, predicted position, correction, new velocity
  float *lambda, *density;
  uint8_t* state;
  // grid: bucket per particle, particle indices sorted by bucket, range of each bucket
  uint32_t* bucket;
  int* sorted;
  int *bucketStart, *bucketEnd;
  // neighbour lists, kMaxNeighbours slots per particle
  int *neighbourCount, *neighbours;
  int *wallCount, *walls;
  int *bodyCount, *bodyNeighbours;  // body particles
  // Per-particle mass and the spray state (SprayKernels.hpp). Liquid: diameter = equivalent
  // sphere of its mass; spray: diameter of one physical droplet of the parcel (multiplicity
  // w = mass / (rho_w pi d^3 / 6)). energy = fragmentation reservoir E_b (J).
  float *mass, *diameter, *energy;
  float *area, *impact;  // exposed area (m^2), squared impact speed of this step (m^2/s^2)
  F3 *normal, *tension;  // grad c (into the liquid), surface tension acceleration
  float* denseTime;      // spray: how long the parcel has been in a dense, calm cloud (s)
  int* partner;          // spray: chosen pair partner of this step (-1: none)
  long long* deposit;    // liquid: mass and momentum deposited by spray this step (4 per particle, fixed point)
};

// Wall (boundary) particles: static, stored already sorted by bucket.
struct Wall {
  int count;
  const F3* x;
  const int *bucketStart, *bucketEnd;
};

// One rigid body as the fluid sees it (a sphere or a box). The pose is the body's predicted
// pose for this step; the fluid moves it by `moved` and turns it by `turned`, which the host
// turns into velocity changes (moved / dt, turned / dt) after the step.
struct RigidBody {
  F3 centre;
  Quat rotation;
  float inverseMass;         // 0 = fixed or kinematic: pushes water, measures the force, never moves
  float inverseInertia[9];   // world space, row major
  float radius;              // spheres
  int box;                   // 1: a box with half edges halfSize (body frame), 0: a sphere
  F3 halfSize;
  F3 moved, turned;          // total correction of this step
  long long push[6];         // water reaction of the current iteration: linear, angular (kg m)
  long long reaction[6];     // water reaction summed over the step
  long long contact[3];      // basin pushes of the current iteration, summed over body particles
  int contactCount;          // body particles that were pushed
};

// Body particles: fixed offsets in the body frame, world positions recomputed from the pose.
struct Bodies {
  int count;  // rigid bodies
  RigidBody* body;
  int particleCount;
  const F3* local;      // offset from the centre, body frame
  const int* owner;     // body index, or kDeformable (position set by the host)
  const float* weight;  // mass-equivalent volume weight psi (= water mass for one rest volume)
  const float* reach;   // deformable particles: keep-out distance as a multiple of one spacing (shrinks with a bitten fruit)
  F3* x;                // world position
  long long* reaction;  // deformable particles: water reaction summed over the step (3 per particle, kg m)
  uint32_t* bucket;
  int* sorted;
  int *bucketStart, *bucketEnd;
};

// ---------------------------------------------------------------- kernels and grid helpers
FFT_HD inline float poly6(const Params& c, float r2) {
  if (r2 >= c.h2) return 0;
  float d = c.h2 - r2;
  return c.poly6Factor * d * d * d;
}

// Gradient of the spiky kernel with respect to the first particle (d = p_i - p_j).
FFT_HD inline F3 spikyGradient(const Params& c, F3 d) {
  float r = sqrtf(dot(d, d));
  if (r >= c.h || r < 1e-9f) return {0, 0, 0};
  return (c.spikyFactor * (c.h - r) * (c.h - r) / r) * d;
}

// s_corr = -k (W(r) / W(delta q))^n, against clustering at the free surface.
FFT_HD inline float artificialPressure(const Params& c, float r2) {
  float ratio = poly6(c, r2) / c.tensileReference, power = 1;
  for (int n = 0; n < c.tensileExponent; ++n) power *= ratio;
  return -c.tensileStrength * power;
}

struct Cell {
  int x, y, z;
};
FFT_HD inline Cell cellOf(const Params& c, F3 p) {
  return {int(floorf(p.x / c.h)), int(floorf(p.y / c.h)), int(floorf(p.z / c.h))};
}
FFT_HD inline bool sameCell(Cell a, Cell b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
FFT_HD inline uint32_t bucketOf(const Params& c, Cell cell) {
  uint32_t hash = uint32_t(cell.x) * 73856093u ^ uint32_t(cell.y) * 19349663u ^ uint32_t(cell.z) * 83492791u;
  return hash & (c.tableSize - 1);
}

// After sorting `sorted` by bucket, slot k marks where its bucket starts and ends.
FFT_HD inline void markBucketRange(int k, int count, const uint32_t* bucket, const int* sorted, int* start, int* end) {
  uint32_t b = bucket[sorted[k]];
  if (b == kNoBucket) return;
  if (k == 0 || bucket[sorted[k - 1]] != b) start[b] = k;
  if (k == count - 1 || bucket[sorted[k + 1]] != b) end[b] = k + 1;
}

// How far p (a particle centre) is inside the terrain heightfield, along the unit normal of
// the triangle below it (two triangles per cell, diagonal from lower left to upper right).
// False outside the grid or without a heightfield.
FFT_HD inline bool terrainContact(const Params& c, F3 p, F3& normal, float& depth, float radius) {
  if (!c.heightfield) return false;
  float gx = (p.x-c.terrainOrigin)/c.terrainCell, gy = (p.y-c.terrainOrigin)/c.terrainCell;
  if (!(gx >= 0 && gy >= 0 && gx < c.terrainWidth-1 && gy < c.terrainWidth-1)) return false;
  int i = int(gx), j = int(gy);
  const float* row = c.heightfield + j*c.terrainWidth+i;
  float u = gx-i, v = gy-j;
  float dx = u >= v ? row[1]-row[0] : row[c.terrainWidth+1]-row[c.terrainWidth];
  float dy = u >= v ? row[c.terrainWidth+1]-row[1] : row[c.terrainWidth]-row[0];
  float bed = row[0]+u*dx+v*dy;
  normal = {-dx/c.terrainCell,-dy/c.terrainCell,1};
  float length = sqrtf(dot(normal,normal));
  normal = (1.0f/length)*normal;
  depth = (bed-p.z)/length + radius;  // vertical gap projected onto the normal
  return true;
}
FFT_HD inline bool terrainContact(const Params& c, F3 p, F3& normal, float& depth) {
  return terrainContact(c, p, normal, depth, c.radius);
}

// Geometric non-penetration: keep the centre `radius` (default: half a spacing) away from the
// ground and every solid; a point inside a (grown) box leaves through the nearest face.
FFT_HD inline F3 keepOutOfSolids(const Params& c, F3 p, float radius) {
  if (p.z < c.groundZ + radius) p.z = c.groundZ + radius;
  F3 normal;
  float depth;
  if (terrainContact(c, p, normal, depth, radius) && depth > 0) p += depth*normal;
  for (int s = 0; s < c.solidCount; ++s) {
    F3 lo = c.solids[s].min - F3{radius, radius, radius};
    F3 hi = c.solids[s].max + F3{radius, radius, radius};
    if (!inside({lo, hi}, p)) continue;
    float* coord[3] = {&p.x, &p.y, &p.z};
    float low[3] = {lo.x, lo.y, lo.z}, high[3] = {hi.x, hi.y, hi.z};
    int axis = 0;
    float target = low[0], smallest = 1e30f;
    for (int a = 0; a < 3; ++a) {
      if (*coord[a] - low[a] < smallest) smallest = *coord[a] - low[a], axis = a, target = low[a];
      if (high[a] - *coord[a] < smallest) smallest = high[a] - *coord[a], axis = a, target = high[a];
    }
    *coord[axis] = target;
  }
  return p;
}
FFT_HD inline F3 keepOutOfSolids(const Params& c, F3 p) { return keepOutOfSolids(c, p, c.radius); }

// Keeps a water particle `radius` outside every rigid body near it; the push -m delta goes to
// the body. Only bodies with a surface particle among i's neighbours are tested (they are the
// only ones within reach), so the cost does not grow with the number of bodies. A sphere is
// pushed along the normal through its centre (no torque); a box through the nearest face of
// its grown box, with the torque about its centre. Deformable body particles lie half a
// spacing inside the body surface, so water particle i keeps one spacing (2 radius) away from
// each of its deformable neighbours; the push goes to that particle.
FFT_HD inline F3 keepOutOfBodies(int i, Water w, const Params& c, Bodies b, F3 p) {
  int near[8], nearCount = 0;  // the rigid bodies among the neighbours (a few at most)
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    int owner = b.owner[k];
    if (owner == kDeformable) continue;
    bool seen = false;
    for (int m = 0; m < nearCount; ++m) seen |= near[m] == owner;
    if (!seen && nearCount < 8) near[nearCount++] = owner;
  }
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    if (b.owner[k] != kDeformable) continue;
    F3 d = p - b.x[k];
    float minimum = 2 * c.radius * b.reach[k], distance2 = dot(d, d);
    if (distance2 >= minimum * minimum) continue;
    float distance = sqrtf(distance2);
    F3 normal = distance > 1e-6f ? (1.0f / distance) * d : F3{0, 0, 1};
    F3 delta = (minimum - distance) * normal;
    p += delta;
    atomicAddFixed(b.reaction + 3 * k, -w.mass[i] * delta);
  }
  for (int m = 0; m < nearCount; ++m) {
    RigidBody* body = &b.body[near[m]];
    F3 d = p - body->centre;
    if (body->box) {
      F3 q = unrotate(body->rotation, d);  // body frame
      float e[3] = {body->halfSize.x + c.radius, body->halfSize.y + c.radius, body->halfSize.z + c.radius};
      float v[3] = {q.x, q.y, q.z};
      if (fabsf(v[0]) >= e[0] || fabsf(v[1]) >= e[1] || fabsf(v[2]) >= e[2]) continue;
      int axis = 0;
      for (int a = 1; a < 3; ++a)
        if (e[a] - fabsf(v[a]) < e[axis] - fabsf(v[axis])) axis = a;
      float out[3] = {0, 0, 0};
      out[axis] = (v[axis] >= 0 ? 1.0f : -1.0f) * (e[axis] - fabsf(v[axis]));
      F3 delta = rotate(body->rotation, F3{out[0], out[1], out[2]});
      p += delta;
      F3 reaction = -w.mass[i] * delta;
      atomicAddFixed(body->push, reaction);
      atomicAddFixed(body->push + 3, cross(d, reaction));
      continue;
    }
    float minimum = body->radius + c.radius, distance2 = dot(d, d);
    if (distance2 >= minimum * minimum) continue;
    float distance = sqrtf(distance2);
    F3 normal = distance > 1e-6f ? (1.0f / distance) * d : F3{0, 0, 1};
    F3 delta = (minimum - distance) * normal;
    p += delta;
    atomicAddFixed(body->push, -w.mass[i] * delta);
  }
  return p;
}

// ---------------------------------------------------------------- body phases

// Body particle k at the body's current pose.
FFT_HD inline void placeBodyParticle(int k, Bodies b) {
  if (b.owner[k] == kDeformable) return;  // placed by the host
  const RigidBody& body = b.body[b.owner[k]];
  b.x[k] = body.centre + rotate(body.rotation, b.local[k]);
}

FFT_HD inline void computeBodyBucket(int k, Bodies b, const Params& c) {
  b.bucket[k] = bucketOf(c, cellOf(c, b.x[k]));
  b.sorted[k] = k;
}

// Body against the basin: each body particle is kept out of the solids like water (it lies
// half a spacing inside the body surface, so the body surface ends up at the wall). The
// pushes are averaged per body in updateBody; a sphere has no friction, so no torque.
FFT_HD inline void collideBodyParticle(int k, Bodies b, const Params& c) {
  if (b.owner[k] == kDeformable) return;  // deformables meet the basin in DeformableContact
  RigidBody* body = &b.body[b.owner[k]];
  if (body->inverseMass == 0) return;
  F3 delta = keepOutOfSolids(c, b.x[k]) - b.x[k];
  if (dot(delta, delta) == 0) return;
  atomicAddFixed(body->contact, delta);
  atomicAddInt(&body->contactCount, 1);
}

// Moves body i by what this iteration gathered: the water reaction (impulse-like sums in
// kg m divided by mass and inertia) plus the averaged basin push. One thread per body.
FFT_HD inline void updateBody(int i, Bodies b, const Params& c) {
  RigidBody& body = b.body[i];
  F3 linear = fromFixed(body.push), angular = fromFixed(body.push + 3);
  for (int n = 0; n < 6; ++n) {
    body.reaction[n] += body.push[n];
    body.push[n] = 0;
  }
  F3 dx = (c.bodyCoupling * body.inverseMass) * linear;
  const float* I = body.inverseInertia;
  F3 dtheta = c.bodyCoupling * F3{I[0] * angular.x + I[1] * angular.y + I[2] * angular.z,
                                  I[3] * angular.x + I[4] * angular.y + I[5] * angular.z,
                                  I[6] * angular.x + I[7] * angular.y + I[8] * angular.z};
  if (body.contactCount > 0) dx += (1.0f / body.contactCount) * fromFixed(body.contact);
  body.contact[0] = body.contact[1] = body.contact[2] = 0;
  body.contactCount = 0;
  body.centre += dx;
  body.moved += dx;
  body.rotation = turn(body.rotation, dtheta);
  body.turned += dtheta;
}

// ---------------------------------------------------------------- the phases of one step

// Air drag as a relaxation rate k (1/s): dv/dt = -k (v - u_air). Drag force
// F = 1/2 rho_a C_D A |U| U on a body of mass m, exposed area A and diameter d, with the
// Schiller-Naumann C_D = 24/Re (1 + 0.15 Re^0.687) below Re = 1000 and 0.44 above, written so
// that Re -> 0 gives Stokes drag: k = 12 mu_a f(Re) A / (m d). A sphere (A = pi d^2/4,
// m = rho_w pi d^3/6) gives k = 18 mu_a f / (rho_w d^2) = f / tau_p, i.e. the acceleration
// a = -(C / r) |U| U with C = 3 rho_a C_D(Re) / (8 rho_w) and r = d/2 the radius of ONE droplet
// of a parcel: a parcel of w droplets has w times the mass and w times the drag, so its rate is
// the droplet's.
FFT_HD inline float dragFactor(float reynolds) {
  return reynolds < 1000 ? 1 + .15f * powf(reynolds, .687f) : .44f / 24 * reynolds;
}
// d ln k / d ln U: how fast the rate changes with the speed (0 Stokes, 1 Newton).
FFT_HD inline float dragSensitivity(float reynolds) {
  if (reynolds >= 1000) return 1;
  float t = .15f * powf(reynolds, .687f);
  return .687f * t / (1 + t);
}
FFT_HD inline float dragRate(const Params& c, float speed, float diameter, float area, float mass) {
  if (c.airViscosity <= 0) return 0;  // vacuum
  float reynolds = c.airDensity * speed * diameter / c.airViscosity;
  return 12 * c.airViscosity * dragFactor(reynolds) * area / (mass * diameter);
}
FFT_HD inline float sphereDragRate(const Params& c, float speed, float diameter) {
  if (c.airViscosity <= 0) return 0;  // vacuum
  float reynolds = c.airDensity * speed * diameter / c.airViscosity;
  return 18 * c.airViscosity * dragFactor(reynolds) / (c.restDensity * diameter * diameter);
}

// phi1(x) = (1 - e^-x) / x and phi2(x) = (x - 1 + e^-x) / x^2, accurate for small x.
FFT_HD inline float phi1(float x) { return x < 1e-4f ? 1 - .5f * x : -expm1f(-x) / x; }
FFT_HD inline float phi2(float x) { return x < 1e-2f ? .5f - x / 6 + x * x / 24 : (x - 1 + expf(-x)) / (x * x); }

// 1 + 2. Apply gravity and predict the position. A particle that drained last step is now
//        parked: the host has seen it (it reads the states after every step), so the flag is
//        cleared here, where the GPU's own copy is updated too.
//        With spray: liquid at the free surface also gets last step's surface tension and the
//        air drag on its exposed area; a spray parcel gets gravity minus the air's buoyancy and
//        the drag on its droplets. Over a substep tau the rate k is frozen and the relative
//        velocity U' = -k U + g is integrated exactly (unconditionally stable, also for droplets
//        that relax in 1e-4 s): U1 = e^-k tau U0 + tau phi1 g, and the path int U = tau phi1 U0 +
//        tau^2 phi2 g. k is re-evaluated per substep, at the substep's mean speed (predictor-
//        corrector), and the substeps keep k tau dlnk/dlnU <= 0.2 (at most 64): quadratic drag
//        decays as 1/(1 + k t), not as e^-k t. A parcel moves by the path, not by
//        dt times its end velocity (a 10 um droplet would otherwise travel 0 instead of its
//        stopping distance); its end velocity is kept (updateVelocity). Liquid keeps
//        p = x + dt v (PBF).
//        Energy: the drag work W = m (g . int U - 1/2 (|U1|^2 - |U0|^2)) >= 0 is exactly the
//        kinetic energy the drag took out (stationary air: 1/2 m (U0^2 - U1^2) without gravity;
//        gravity's work g . int U is booked apart). The reservoir gets
//        eta_a (1 - We_c / We)+ W, We = rho_a U^2 d / sigma at the substep's start: below the
//        critical Weber number the aerodynamic load is held elastically by surface tension and
//        no deformation energy accumulates; at We >> We_c all of eta_a W counts (the Pilch-Erdman
//        calibration of eta_a). Breakup thus gets no energy once fragments are stable.
FFT_HD inline void predict(int i, Water w, const Params& c) {
  if (w.state[i] == kJustDrained) w.state[i] = kParked;
  uint8_t s = w.state[i];
  if (s != kActive && s != kSpray) return;
  if (!c.spray) {
    w.v[i] += c.dt * c.gravity;
    w.p[i] = w.x[i] + c.dt * w.v[i];
    return;
  }
  w.impact[i] = 0;
  bool spray = s == kSpray;
  F3 g = spray ? (1 - c.airDensity / c.restDensity) * c.gravity : c.gravity;
  F3 v = w.v[i];
  if (!spray) v += c.dt * w.tension[i];
  F3 u = v - c.airVelocity, start = u, path = {0, 0, 0};
  float m = w.mass[i], d = w.diameter[i], area = w.area[i];
  bool drag = c.airViscosity > 0 && (spray || area > 0);
  int substeps = 1;
  if (drag) {  // from the rate at the start and at the ballistic end of the step
    float worst = 0;
    for (int e = 0; e < 2; ++e) {
      F3 ue = e ? u + c.dt * g : u;
      float speed = sqrtf(dot(ue, ue)), reynolds = c.airDensity * speed * d / c.airViscosity;
      float k = spray ? sphereDragRate(c, speed, d) : dragRate(c, speed, d, area, m);
      worst = fmaxf(worst, k * c.dt * dragSensitivity(reynolds));
    }
    substeps = worst < 12.6f ? 1 + int(worst / .2f) : 64;
  }
  float tau = c.dt / substeps, work = 0, input = 0;
  for (int n = 0; n < substeps; ++n) {
    float speed = sqrtf(dot(u, u)), k = 0;
    if (drag) k = spray ? sphereDragRate(c, speed, d) : dragRate(c, speed, d, area, m);
    float x = k * tau, p1 = phi1(x);
    F3 travelled = (tau * p1) * u + (tau * tau * phi2(x)) * g;
    if (drag && x > 1e-3f) {  // corrector: the rate at the substep's mean speed |int U| / tau
      float mean = sqrtf(dot(travelled, travelled)) / tau;
      k = spray ? sphereDragRate(c, mean, d) : dragRate(c, mean, d, area, m);
      x = k * tau, p1 = phi1(x);
      travelled = (tau * p1) * u + (tau * tau * phi2(x)) * g;
    }
    float decay = expf(-x);
    F3 u1 = decay * u + (tau * p1) * g;
    float lost = 0;
    if (x > .05f) {
      lost = m * (dot(g, travelled) - .5f * (dot(u1, u1) - dot(u, u)));
    } else if (x > 0) {  // Simpson on k |U|^2 (the difference above would cancel)
      F3 mid = expf(-.5f * x) * u + (.5f * tau * phi1(.5f * x)) * g;
      lost = m * k * tau / 6 * (dot(u, u) + 4 * dot(mid, mid) + dot(u1, u1));
    }
    lost = fmaxf(lost, 0);
    float weber = c.surfaceTension > 0 ? c.airDensity * speed * speed * d / c.surfaceTension : 0;
    float supercritical = weber > c.weberCritical ? 1 - c.weberCritical / weber : 0;
    work += lost, input += c.aeroEfficiency * supercritical * lost;
    path += travelled;
    u = u1;
  }
  w.energy[i] += input;
  if (c.ledger) {
    book(c, kDragWork, work), book(c, kAeroInput, input);
    book(c, kDragImpulse, m * (u - start - c.dt * g));
    book(c, kBodyImpulse, (m * c.dt) * g);
  }
  w.v[i] = c.airVelocity + u;
  if (spray) {
    w.p[i] = w.x[i] + (c.dt * c.airVelocity + path);
    w.dp[i] = w.p[i];  // the drag's prediction; updateVelocity keeps v unless a solid moved p
  } else {
    w.p[i] = w.x[i] + c.dt * w.v[i];
  }
}

// 3. Spatial cell key: the grid bucket of the predicted position (parked and free slots: none).
FFT_HD inline void computeBucket(int i, Water w, const Params& c) {
  w.bucket[i] = w.state[i] == kActive || w.state[i] == kSpray ? bucketOf(c, cellOf(c, w.p[i])) : kNoBucket;
  w.sorted[i] = i;
}

// 4. Construct the grid. bucketStart must be reset to -1 before.
FFT_HD inline void findBucketRange(int k, Water w) {
  markBucketRange(k, w.count, w.bucket, w.sorted, w.bucketStart, w.bucketEnd);
}

// 5. Neighbours closer than h, from the 27 surrounding cells. Two cells may hash into the
//    same bucket, so a candidate only counts if it really lies in the cell being visited.
//    Liquid lists only liquid neighbours (spray is not part of the PBF constraints); a spray
//    parcel lists liquid and spray, but no walls or bodies.
FFT_HD inline void findNeighbours(int i, Water w, Wall wall, Bodies b, const Params& c) {
  w.neighbourCount[i] = w.wallCount[i] = w.bodyCount[i] = 0;
  if (w.state[i] != kActive && w.state[i] != kSpray) return;
  bool liquid = w.state[i] == kActive;
  F3 pi = w.p[i];
  Cell home = cellOf(c, pi);
  int found = 0, foundWalls = 0, foundBodies = 0;
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
      for (int dz = -1; dz <= 1; ++dz) {
        Cell cell = {home.x + dx, home.y + dy, home.z + dz};
        uint32_t bucket = bucketOf(c, cell);
        for (int k = w.bucketStart[bucket]; k >= 0 && k < w.bucketEnd[bucket]; ++k) {
          int j = w.sorted[k];
          F3 d = pi - w.p[j];
          if (j == i || !sameCell(cellOf(c, w.p[j]), cell) || dot(d, d) >= c.h2) continue;
          if (liquid && w.state[j] != kActive) continue;
          if (found < kMaxNeighbours) w.neighbours[i * kMaxNeighbours + found++] = j;
        }
        if (!liquid) continue;
        for (int k = wall.bucketStart[bucket]; k >= 0 && k < wall.bucketEnd[bucket]; ++k) {
          F3 d = pi - wall.x[k];
          if (!sameCell(cellOf(c, wall.x[k]), cell) || dot(d, d) >= c.h2) continue;
          if (foundWalls < kMaxNeighbours) w.walls[i * kMaxNeighbours + foundWalls++] = k;
        }
        if (b.particleCount == 0) continue;
        // Body particles move a little during the iterations; their distance is recomputed
        // each time, the list itself is kept for the whole step (like the water's).
        for (int k = b.bucketStart[bucket]; k >= 0 && k < b.bucketEnd[bucket]; ++k) {
          int j = b.sorted[k];
          F3 d = pi - b.x[j];
          if (!sameCell(cellOf(c, b.x[j]), cell) || dot(d, d) >= c.h2) continue;
          if (foundBodies < kMaxNeighbours) w.bodyNeighbours[i * kMaxNeighbours + foundBodies++] = j;
        }
      }
  w.neighbourCount[i] = found;
  w.wallCount[i] = foundWalls;
  w.bodyCount[i] = foundBodies;
}

// 6. Density and Lagrange multiplier, recomputed from the current predicted positions with
//    the neighbour lists of this step: C_i = rho_i / rho_0 - 1,
//    lambda_i = -C_i / (sum_k |grad_k C_i|^2 + epsilon). Wall and body particles count in the
//    density and in grad_i C_i but have no constraint of their own.
//    Per-particle masses m_k (spray returned to the liquid): grad_j C_i = m_j / rho_0 grad W and
//    mass-weighted PBD (inverse mass m_0 / m_k, so equal masses give plain PBF):
//    lambda_i = -C_i / (m_0/m_i |grad_i C_i|^2 + sum_j m_0/m_j |grad_j C_i|^2 + epsilon).
FFT_HD inline void computeLambda(int i, Water w, Wall wall, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 pi = w.p[i];
  float rho = w.mass[i] * poly6(c, 0);  // the particle itself
  F3 gradientI = {0, 0, 0};
  float sumGradient2 = 0;
  float scale = c.mass / c.restDensity;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    F3 d = pi - w.p[j];
    rho += w.mass[j] * poly6(c, dot(d, d));
    F3 gradientJ = (w.mass[j] / c.restDensity) * spikyGradient(c, d);
    gradientI += gradientJ;
    sumGradient2 += (c.mass / w.mass[j]) * dot(gradientJ, gradientJ);
  }
  for (int n = 0; n < w.wallCount[i]; ++n) {
    F3 d = pi - wall.x[w.walls[i * kMaxNeighbours + n]];
    rho += c.mass * poly6(c, dot(d, d));
    gradientI += scale * spikyGradient(c, d);
  }
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    F3 d = pi - b.x[k];
    rho += b.weight[k] * poly6(c, dot(d, d));
    gradientI += (b.weight[k] / c.restDensity) * spikyGradient(c, d);
  }
  w.density[i] = rho;
  float C = rho / c.restDensity - 1;
  if (C < 0) C *= c.cohesion;  // the pull on thin water (cohesion); 1 = plain PBF
  w.lambda[i] = -C / (sumGradient2 + (c.mass / w.mass[i]) * dot(gradientI, gradientI) + c.relaxation);
}

// 7. PBF correction dp_i = m/rho_0 sum_j (lambda_i + lambda_j + s_corr) grad W(p_i - p_j);
//    wall and body particles have no constraint of their own (lambda_j = 0). The part caused
//    by a body particle is given back to its body with the opposite sign: this carries the
//    pressure of the water (buoyancy) to the body, not only the collisions.
//    With masses: dp_i = 1/rho_0 sum_j (m_0 (lambda_i m_j/m_i + lambda_j) + m_j s_corr) grad W,
//    so m_i dp_i + m_j dp_j = 0 for every pair (momentum) and equal masses give the line above.
//    Walls have the mass m_0, body particles their weight psi.
FFT_HD inline void computeCorrection(int i, Water w, Wall wall, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 pi = w.p[i], sum = {0, 0, 0};
  float share = c.mass / w.mass[i];  // m_0 / m_i
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    F3 d = pi - w.p[j];
    float mj = w.mass[j] / c.mass;
    sum += (w.lambda[i] * share * mj + w.lambda[j] + mj * artificialPressure(c, dot(d, d))) * spikyGradient(c, d);
  }
  for (int n = 0; n < w.wallCount[i]; ++n) {
    F3 d = pi - wall.x[w.walls[i * kMaxNeighbours + n]];
    sum += (w.lambda[i] * share + artificialPressure(c, dot(d, d))) * spikyGradient(c, d);
  }
  F3 fromBodies = {0, 0, 0};
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    F3 d = pi - b.x[k];
    F3 delta = ((b.weight[k] / c.restDensity) * (w.lambda[i] * share + artificialPressure(c, dot(d, d)))) * spikyGradient(c, d);
    fromBodies += delta;
    F3 reaction = -w.mass[i] * delta;
    if (b.owner[k] == kDeformable) {
      atomicAddFixed(b.reaction + 3 * k, reaction);
      continue;
    }
    RigidBody* body = &b.body[b.owner[k]];
    atomicAddFixed(body->push, reaction);
    atomicAddFixed(body->push + 3, cross(b.x[k] - body->centre, reaction));
  }
  w.dp[i] = (c.mass / c.restDensity) * sum + fromBodies;
}

// Friction of water with the ground, position based (Macklin et al. 2014, "Unified particle
// physics", eqs. 24-25, one mu for static and kinetic): where the corrected position p is
// `depth` below the ground's contact height, the step's sideways move p - x (x: position at the
// start of the step) shrinks by at most mu * depth, i.e. stops if it is shorter. Sliding on its
// own a particle sinks g dt^2 per step, which gives the Coulomb deceleration mu g. Water in the
// basin never touches the ground (z = groundZ), only water that left it.
FFT_HD inline F3 groundFriction(const Params& c, F3 x, F3 p) {
  float depth = c.groundZ + c.radius - p.z;
  if (c.groundFriction <= 0 || depth <= 0) return p;
  F3 slide = {p.x - x.x, p.y - x.y, 0};
  float length = sqrtf(dot(slide, slide)), limit = c.groundFriction * depth;
  return p - (length <= limit ? slide : (limit / length) * slide);
}

// The same Coulomb friction on the terrain heightfield (river and lake beds): the slide
// along the triangle's plane shrinks by at most mu * depth, depth measured along its normal.
FFT_HD inline F3 terrainFriction(const Params& c, F3 x, F3 p) {
  F3 normal;
  float depth;
  if (c.groundFriction <= 0 || !terrainContact(c, p, normal, depth) || depth <= 0) return p;
  F3 slide = p - x;
  slide = slide - dot(slide, normal) * normal;
  float length = sqrtf(dot(slide, slide)), limit = c.groundFriction * depth;
  return p - (length <= limit ? slide : (limit / length) * slide);
}

// 8. Apply the correction, then ground and terrain friction, basin and body collisions.
//    Spray parcels only meet the solids (their droplets' radius away), without friction from
//    the PBF depth (they are not part of the constraint). With spray, the speed a particle loses
//    against the solids in the first iteration is kept as its impact speed of this step.
FFT_HD inline void applyCorrection(int i, Water w, Bodies b, const Params& c) {
  uint8_t s = w.state[i];
  if (s == kSpray) {
    F3 p = w.p[i], kept = keepOutOfSolids(c, p, .5f * w.diameter[i]);
    F3 d = kept - p;
    float pushed = dot(d, d);
    if (c.firstIteration) w.impact[i] = fmaxf(w.impact[i], pushed / (c.dt * c.dt));
    if (pushed > 0) {  // droplets that touch a solid wet it and stop sliding along it
      F3 n = (1 / sqrtf(pushed)) * d, step = kept - w.x[i];
      kept = kept - (step - dot(step, n) * n);
    }
    w.p[i] = kept;
    return;
  }
  if (s != kActive) return;
  F3 p = w.p[i] + w.dp[i];
  p = terrainFriction(c, w.x[i], groundFriction(c, w.x[i], p));
  F3 kept = keepOutOfSolids(c, p);
  if (c.spray && c.firstIteration) {
    F3 d = kept - p;
    w.impact[i] = fmaxf(w.impact[i], dot(d, d) / (c.dt * c.dt));
  }
  w.p[i] = b.particleCount > 0 ? keepOutOfBodies(i, w, c, b, kept) : kept;
}

// 9. Velocity from the corrected position.
FFT_HD inline void updateVelocity(int i, Water w, const Params& c) {
  if (w.state[i] == kSpray && c.spray) {  // end velocity of the drag, plus what a solid did to p
    w.v[i] += (1.0f / c.dt) * (w.p[i] - w.dp[i]);
    return;
  }
  if (w.state[i] != kActive && w.state[i] != kSpray) return;
  F3 before = w.v[i];
  w.v[i] = (1.0f / c.dt) * (w.p[i] - w.x[i]);
  if (!c.spray || w.state[i] != kActive) return;
  // Kinetic energy the constraints and solids took from this particle this step (impacts on
  // water and solids), kept in lambda (free after the iterations) for the reservoir (S2). A
  // particle at rest loses the step's gravity kick 1/2 m (g dt)^2 every step without any impact:
  // that part is not counted.
  float change = .5f * w.mass[i] * (dot(w.v[i], w.v[i]) - dot(before, before));
  w.lambda[i] = fmaxf(0, -change - .5f * w.mass[i] * c.dt * c.dt * dot(c.gravity, c.gravity));
  book(c, kPbfKinetic, change);
  if (change < 0) book(c, kPbfLoss, -change);
}

// 10. XSPH viscosity: blend towards the neighbours' velocities (written to vNew). Spray: none.
FFT_HD inline void applyViscosity(int i, Water w, const Params& c) {
  if (w.state[i] == kSpray) w.vNew[i] = w.v[i];
  if (w.state[i] != kActive) return;
  F3 blend = {0, 0, 0};
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    F3 d = w.p[i] - w.p[j];
    blend += (w.mass[j] / w.density[j] * poly6(c, dot(d, d))) * (w.v[j] - w.v[i]);
  }
  w.vNew[i] = w.v[i] + c.viscosity * blend;
  if (c.ledger) {
    float change = .5f * w.mass[i] * (dot(w.vNew[i], w.vNew[i]) - dot(w.v[i], w.v[i]));
    book(c, kPbfKinetic, change);
    if (change < 0) book(c, kPbfLoss, -change);
  }
}

// 11. Commit the new state; a particle that has entered the drain, or (optional) has gone too far
//     sideways from the basin, leaves the simulation.
// One unit of the drain's budget for this step, if any is left (atomic: threads race for it).
FFT_HD inline bool takeFromBudget(int* budget) {
  if (!budget) return true;
#ifdef __CUDA_ARCH__
  return atomicSub(budget, 1) > 0;
#else
  return __atomic_fetch_sub(budget, 1, __ATOMIC_RELAXED) > 0;
#endif
}

FFT_HD inline void commit(int i, Water w, const Params& c) {
  if (w.state[i] == kSpray) {  // spray never drains; beyond the keep region it is lost
    w.v[i] = w.vNew[i];
    w.x[i] = w.p[i];
    const Box& k = c.keepRegion;
    if (c.hasKeepRegion && (w.x[i].x < k.min.x || w.x[i].x > k.max.x || w.x[i].y < k.min.y || w.x[i].y > k.max.y)) {
      w.state[i] = kFree;
      book(c, kReservoirRemoved, w.energy[i]);
      w.energy[i] = 0;
    }
    return;
  }
  if (w.state[i] != kActive) return;
  w.v[i] = w.vNew[i];
  w.x[i] = w.p[i];
  if (c.hasDrain && inside(c.drain, w.x[i]) && takeFromBudget(c.drainBudget)) w.state[i] = kJustDrained;
  const Box& k = c.keepRegion;
  if (c.hasKeepRegion && (w.x[i].x < k.min.x || w.x[i].x > k.max.x || w.x[i].y < k.min.y || w.x[i].y > k.max.y))
    w.state[i] = kJustDrained;
  if (w.state[i] == kJustDrained && c.spray) {  // pumped water comes back calm (no stale reservoir)
    book(c, kReservoirRemoved, w.energy[i]);
    w.energy[i] = 0;
  }
}
}  // namespace fft::pbf
