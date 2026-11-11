#pragma once
// Per-particle steps of the Position Based Fluids solver, written once and run both on the
// CPU (one OpenMP loop per phase) and on the GPU (one CUDA kernel per phase).
//
// Jacobi style: every function handles ONE particle i and only reads values that the
// previous phase finished for all particles, so all particles of a phase run in parallel.
// Plain float structs and raw pointers keep the code usable in CUDA device code.
#include <cmath>
#include <cstdint>

#ifdef __CUDACC__
#define FFT_HD __host__ __device__
#else
#define FFT_HD
#endif

namespace fft::pbf {

// ---------------------------------------------------------------- small vector type
struct F3 {
  float x, y, z;
};
FFT_HD inline F3 operator+(F3 a, F3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
FFT_HD inline F3 operator-(F3 a, F3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
FFT_HD inline F3 operator*(float s, F3 a) { return {s * a.x, s * a.y, s * a.z}; }
FFT_HD inline F3& operator+=(F3& a, F3 b) { return a = a + b; }
FFT_HD inline float dot(F3 a, F3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

struct Box {
  F3 min, max;
};
FFT_HD inline bool inside(const Box& b, F3 p) {
  return p.x > b.min.x && p.y > b.min.y && p.z > b.min.z && p.x < b.max.x && p.y < b.max.y && p.z < b.max.z;
}

// ---------------------------------------------------------------- settings and data
constexpr int kMaxSolids = 32;
constexpr int kMaxNeighbours = 64;       // per particle and per kind (water / wall)
constexpr uint32_t kNoBucket = 0xffffffffu;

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
  // world
  F3 gravity;
  float dt, groundZ;
  int solidCount;
  Box solids[kMaxSolids];
  int hasDrain;
  Box drain;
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
};

// Wall (boundary) particles: static, stored already sorted by bucket.
struct Wall {
  int count;
  const F3* x;
  const int *bucketStart, *bucketEnd;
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

// Geometric non-penetration: keep the centre `radius` away from the ground and every solid;
// a point inside a (grown) box leaves through the nearest face.
FFT_HD inline F3 keepOutOfSolids(const Params& c, F3 p) {
  if (p.z < c.groundZ + c.radius) p.z = c.groundZ + c.radius;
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

// 4. Construct the grid. After sorting `sorted` by bucket, slot k marks where its bucket
//    starts and ends. bucketStart must be reset to -1 before.
FFT_HD inline void findBucketRange(int k, Water w) {
  uint32_t b = w.bucket[w.sorted[k]];
  if (b == kNoBucket) return;
  if (k == 0 || w.bucket[w.sorted[k - 1]] != b) w.bucketStart[b] = k;
  if (k == w.count - 1 || w.bucket[w.sorted[k + 1]] != b) w.bucketEnd[b] = k + 1;
}

// 5. Neighbours closer than h, from the 27 surrounding cells. Two cells may hash into the
//    same bucket, so a candidate only counts if it really lies in the cell being visited.
FFT_HD inline void findNeighbours(int i, Water w, Wall wall, const Params& c) {
  w.neighbourCount[i] = w.wallCount[i] = 0;
  if (w.state[i] != kActive) return;
  F3 pi = w.p[i];
  Cell home = cellOf(c, pi);
  int found = 0, foundWalls = 0;
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
      for (int dz = -1; dz <= 1; ++dz) {
        Cell cell = {home.x + dx, home.y + dy, home.z + dz};
        uint32_t b = bucketOf(c, cell);
        for (int k = w.bucketStart[b]; k >= 0 && k < w.bucketEnd[b]; ++k) {
          int j = w.sorted[k];
          F3 d = pi - w.p[j];
          if (j == i || !sameCell(cellOf(c, w.p[j]), cell) || dot(d, d) >= c.h2) continue;
          if (found < kMaxNeighbours) w.neighbours[i * kMaxNeighbours + found++] = j;
        }
        for (int k = wall.bucketStart[b]; k >= 0 && k < wall.bucketEnd[b]; ++k) {
          F3 d = pi - wall.x[k];
          if (!sameCell(cellOf(c, wall.x[k]), cell) || dot(d, d) >= c.h2) continue;
          if (foundWalls < kMaxNeighbours) w.walls[i * kMaxNeighbours + foundWalls++] = k;
        }
      }
  w.neighbourCount[i] = found;
  w.wallCount[i] = foundWalls;
}

// 6. Density and Lagrange multiplier, recomputed from the current predicted positions with
//    the neighbour lists of this step: C_i = rho_i / rho_0 - 1,
//    lambda_i = -C_i / (sum_k |grad_k C_i|^2 + epsilon). Wall particles count in the density
//    and in grad_i C_i but cannot move.
FFT_HD inline void computeLambda(int i, Water w, Wall wall, const Params& c) {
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
  w.density[i] = rho;
  w.lambda[i] = -(rho / c.restDensity - 1) / (sumGradient2 + dot(gradientI, gradientI) + c.relaxation);
}

// 7. PBF correction dp_i = m/rho_0 sum_j (lambda_i + lambda_j + s_corr) grad W(p_i - p_j);
//    wall particles have no constraint of their own (lambda_j = 0).
FFT_HD inline void computeCorrection(int i, Water w, Wall wall, const Params& c) {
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
  w.dp[i] = (c.mass / c.restDensity) * sum;
}

// 8. Apply the correction, then basin collisions.
FFT_HD inline void applyCorrection(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  w.p[i] = keepOutOfSolids(c, w.p[i] + w.dp[i]);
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

// 11. Commit the new state; a particle that has entered the drain leaves the simulation.
FFT_HD inline void commit(int i, Water w, const Params& c) {
  if (w.state[i] != kActive) return;
  w.v[i] = w.vNew[i];
  w.x[i] = w.p[i];
  if (c.hasDrain && inside(c.drain, w.x[i])) w.state[i] = kJustDrained;
}
}  // namespace fft::pbf
