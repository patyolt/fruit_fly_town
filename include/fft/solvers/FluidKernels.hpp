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
constexpr uint8_t kActive = 1;
constexpr uint8_t kJustDrained = 2;  // entered the drain this step; the host parks it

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
};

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
FFT_HD inline bool terrainContact(const Params& c, F3 p, F3& normal, float& depth) {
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
  depth = (bed-p.z)/length + c.radius;  // vertical gap projected onto the normal
  return true;
}

// Geometric non-penetration: keep the centre `radius` away from the ground and every solid;
// a point inside a (grown) box leaves through the nearest face.
FFT_HD inline F3 keepOutOfSolids(const Params& c, F3 p) {
  if (p.z < c.groundZ + c.radius) p.z = c.groundZ + c.radius;
  F3 normal;
  float depth;
  if (terrainContact(c, p, normal, depth) && depth > 0) p += depth*normal;
  for (int s = 0; s < c.solidCount; ++s) {
    F3 lo = c.solids[s].min - F3{c.radius, c.radius, c.radius};
    F3 hi = c.solids[s].max + F3{c.radius, c.radius, c.radius};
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
    atomicAddFixed(b.reaction + 3 * k, -c.mass * delta);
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
      F3 reaction = -c.mass * delta;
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
    atomicAddFixed(body->push, -c.mass * delta);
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

// 1 + 2. Apply gravity and predict the position. A particle that drained last step is now
//        parked: the host has seen it (it reads the states after every step), so the flag is
//        cleared here, where the GPU's own copy is updated too.
FFT_HD inline void predict(int i, Water w, const Params& c) {
  if (w.state[i] == kJustDrained) w.state[i] = kParked;
  if (w.state[i] != kActive) return;
  w.v[i] += c.dt * c.gravity;
  w.p[i] = w.x[i] + c.dt * w.v[i];
}

// 3. Spatial cell key: the grid bucket of the predicted position (parked particles: none).
FFT_HD inline void computeBucket(int i, Water w, const Params& c) {
  w.bucket[i] = w.state[i] == kActive ? bucketOf(c, cellOf(c, w.p[i])) : kNoBucket;
  w.sorted[i] = i;
}

// 4. Construct the grid. bucketStart must be reset to -1 before.
FFT_HD inline void findBucketRange(int k, Water w) {
  markBucketRange(k, w.count, w.bucket, w.sorted, w.bucketStart, w.bucketEnd);
}

// 5. Neighbours closer than h, from the 27 surrounding cells. Two cells may hash into the
//    same bucket, so a candidate only counts if it really lies in the cell being visited.
FFT_HD inline void findNeighbours(int i, Water w, Wall wall, Bodies b, const Params& c) {
  w.neighbourCount[i] = w.wallCount[i] = w.bodyCount[i] = 0;
  if (w.state[i] != kActive) return;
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
          if (found < kMaxNeighbours) w.neighbours[i * kMaxNeighbours + found++] = j;
        }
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
FFT_HD inline void computeLambda(int i, Water w, Wall wall, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 pi = w.p[i];
  float scale = c.mass / c.restDensity;
  float rho = c.mass * poly6(c, 0);  // the particle itself
  F3 gradientI = {0, 0, 0};
  float sumGradient2 = 0;
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    F3 d = pi - w.p[w.neighbours[i * kMaxNeighbours + n]];
    rho += c.mass * poly6(c, dot(d, d));
    F3 gradientJ = scale * spikyGradient(c, d);
    gradientI += gradientJ;
    sumGradient2 += dot(gradientJ, gradientJ);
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
  w.lambda[i] = -C / (sumGradient2 + dot(gradientI, gradientI) + c.relaxation);
}

// 7. PBF correction dp_i = m/rho_0 sum_j (lambda_i + lambda_j + s_corr) grad W(p_i - p_j);
//    wall and body particles have no constraint of their own (lambda_j = 0). The part caused
//    by a body particle is given back to its body with the opposite sign: this carries the
//    pressure of the water (buoyancy) to the body, not only the collisions.
FFT_HD inline void computeCorrection(int i, Water w, Wall wall, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 pi = w.p[i], sum = {0, 0, 0};
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    F3 d = pi - w.p[j];
    sum += (w.lambda[i] + w.lambda[j] + artificialPressure(c, dot(d, d))) * spikyGradient(c, d);
  }
  for (int n = 0; n < w.wallCount[i]; ++n) {
    F3 d = pi - wall.x[w.walls[i * kMaxNeighbours + n]];
    sum += (w.lambda[i] + artificialPressure(c, dot(d, d))) * spikyGradient(c, d);
  }
  F3 fromBodies = {0, 0, 0};
  for (int n = 0; n < w.bodyCount[i]; ++n) {
    int k = w.bodyNeighbours[i * kMaxNeighbours + n];
    F3 d = pi - b.x[k];
    F3 delta = ((b.weight[k] / c.restDensity) * (w.lambda[i] + artificialPressure(c, dot(d, d)))) * spikyGradient(c, d);
    fromBodies += delta;
    F3 reaction = -c.mass * delta;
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
FFT_HD inline void applyCorrection(int i, Water w, Bodies b, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 p = w.p[i] + w.dp[i];
  p = keepOutOfSolids(c, terrainFriction(c, w.x[i], groundFriction(c, w.x[i], p)));
  w.p[i] = b.particleCount > 0 ? keepOutOfBodies(i, w, c, b, p) : p;
}

// 9. Velocity from the corrected position.
FFT_HD inline void updateVelocity(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  w.v[i] = (1.0f / c.dt) * (w.p[i] - w.x[i]);
}

// 10. XSPH viscosity: blend towards the neighbours' velocities (written to vNew).
FFT_HD inline void applyViscosity(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  F3 blend = {0, 0, 0};
  for (int n = 0; n < w.neighbourCount[i]; ++n) {
    int j = w.neighbours[i * kMaxNeighbours + n];
    F3 d = w.p[i] - w.p[j];
    blend += (c.mass / w.density[j] * poly6(c, dot(d, d))) * (w.v[j] - w.v[i]);
  }
  w.vNew[i] = w.v[i] + c.viscosity * blend;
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
  if (w.state[i] != kActive) return;
  w.v[i] = w.vNew[i];
  w.x[i] = w.p[i];
  if (c.hasDrain && inside(c.drain, w.x[i]) && takeFromBudget(c.drainBudget)) w.state[i] = kJustDrained;
  const Box& k = c.keepRegion;
  if (c.hasKeepRegion && (w.x[i].x < k.min.x || w.x[i].x > k.max.x || w.x[i].y < k.min.y || w.x[i].y > k.max.y))
    w.state[i] = kJustDrained;
}
}  // namespace fft::pbf
