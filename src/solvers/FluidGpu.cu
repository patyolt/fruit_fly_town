// CUDA version of the PBF step: every phase of FluidKernels.hpp runs as one kernel with one
// thread per particle. The phases are Jacobi style, so threads never wait for each other
// within a phase; kernel launches on the same stream run one after another.
#include "fft/solvers/FluidGpu.hpp"
#include "fft/solvers/SprayKernels.hpp"
#include <thrust/copy.h>
#include <thrust/iterator/counting_iterator.h>
#include <cuda_runtime.h>
#include <thrust/device_ptr.h>
#include <thrust/execution_policy.h>
#include <thrust/sort.h>
#include <cstring>
#include <stdexcept>
#include <string>

namespace fft {
using namespace pbf;

namespace {
void check(cudaError_t result, const char* what) {
  if (result != cudaSuccess) throw std::runtime_error(std::string("CUDA ") + what + ": " + cudaGetErrorString(result));
}

template <class T>
T* allocate(size_t count) {
  T* pointer = nullptr;
  check(cudaMalloc(&pointer, count * sizeof(T) + 1), "cudaMalloc");
  return pointer;
}

template <class T>
void toGpu(T* gpu, const T* host, size_t count) {
  if (count > 0) check(cudaMemcpy(gpu, host, count * sizeof(T), cudaMemcpyHostToDevice), "upload");
}

template <class T>
void toHost(T* host, const T* gpu, size_t count) {
  if (count > 0) check(cudaMemcpy(host, gpu, count * sizeof(T), cudaMemcpyDeviceToHost), "download");
}

constexpr int kThreads = 256;
int blocks(int n) { return (n + kThreads - 1) / kThreads; }

// One kernel per phase; each thread handles one particle (or one sorted slot, or one body).
__device__ int threadIndex() { return blockIdx.x * blockDim.x + threadIdx.x; }
__global__ void predictKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) predict(i, w, c); }
__global__ void bucketKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) computeBucket(i, w, c); }
__global__ void rangeKernel(Water w) { int k = threadIndex(); if (k < w.count) findBucketRange(k, w); }
__global__ void neighbourKernel(Water w, Wall wall, Bodies b, Params c) { int i = threadIndex(); if (i < w.count) findNeighbours(i, w, wall, b, c); }
__global__ void lambdaKernel(Water w, Wall wall, Bodies b, Params c) { int i = threadIndex(); if (i < w.count) computeLambda(i, w, wall, b, c); }
__global__ void correctionKernel(Water w, Wall wall, Bodies b, Params c) { int i = threadIndex(); if (i < w.count) computeCorrection(i, w, wall, b, c); }
__global__ void applyKernel(Water w, Bodies b, Params c) { int i = threadIndex(); if (i < w.count) applyCorrection(i, w, b, c); }
__global__ void velocityKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) updateVelocity(i, w, c); }
__global__ void viscosityKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) applyViscosity(i, w, c); }
__global__ void commitKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) commit(i, w, c); }
// Spray phases (SprayKernels.hpp)
__global__ void normalKernel(Water w, Wall wall, Bodies b, Params c) { int i = threadIndex(); if (i < w.count) surfaceNormal(i, w, wall, b, c); }
__global__ void surfaceKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) surfaceForces(i, w, c); }
__global__ void detachKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) detachLiquid(i, w, c); }
__global__ void gatherKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) gatherParcel(i, w, c); }
__global__ void parcelKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) updateParcel(i, w, c); }
__global__ void partnerKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) choosePartner(i, w, c); }
__global__ void pairKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) pairUp(i, w, c); }
__global__ void depositKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) takeDeposits(i, w, c); }
struct IsFree {
  const uint8_t* state;
  __device__ bool operator()(int i) const { return state[i] == kFree; }
};
// rigid bodies
__global__ void placeBodyKernel(Bodies b) { int k = threadIndex(); if (k < b.particleCount) placeBodyParticle(k, b); }
__global__ void bodyBucketKernel(Bodies b, Params c) { int k = threadIndex(); if (k < b.particleCount) computeBodyBucket(k, b, c); }
__global__ void bodyRangeKernel(Bodies b) {
  int k = threadIndex();
  if (k < b.particleCount) markBucketRange(k, b.particleCount, b.bucket, b.sorted, b.bucketStart, b.bucketEnd);
}
__global__ void collideBodyKernel(Bodies b, Params c) { int k = threadIndex(); if (k < b.particleCount) collideBodyParticle(k, b, c); }
__global__ void updateBodyKernel(Bodies b, Params c) { int i = threadIndex(); if (i < b.count) updateBody(i, b, c); }
}  // namespace

bool FluidGpu::available() {
  int devices = 0;
  return cudaGetDeviceCount(&devices) == cudaSuccess && devices > 0;
}

FluidGpu::~FluidGpu() { release(); }

void FluidGpu::release() {
  void* buffers[] = {terrainGrid, water.x,         water.v,          water.p,          water.dp,          water.vNew,
                     water.lambda,    water.density,    water.state,      water.bucket,      water.sorted,
                     water.bucketStart, water.bucketEnd, water.neighbourCount, water.neighbours, water.wallCount,
                     water.walls,     water.bodyCount,  water.bodyNeighbours, wallX,          wallStart,
                     wallEnd,         sortKeys,         bodies.body,      (void*)bodies.local, (void*)bodies.owner,
                     (void*)bodies.weight, (void*)bodies.reach, bodies.x,    bodies.bucket,    bodies.sorted,     bodies.bucketStart,
                     bodies.bucketEnd, bodySortKeys,    respawnBuffer,    bodies.reaction, drainBudget,
                     water.mass,      water.diameter,   water.energy,     water.area,        water.impact,
                     water.normal,    water.tension,    water.denseTime,  water.partner,     water.deposit,
                     freeList,        freeTaken,        ledger};
  for (void* buffer : buffers) cudaFree(buffer);
  terrainGrid = nullptr;
  water = {};
  bodies = {};
  wallX = nullptr;
  wallStart = wallEnd = nullptr;
  sortKeys = bodySortKeys = nullptr;
  respawnBuffer = nullptr;
  respawnBytes = 0;
  drainBudget = nullptr;
  freeList = freeTaken = nullptr;
  ledger = nullptr;
}

void FluidGpu::upload(const Water& host, const Wall& hostWall, const Bodies& hostBodies, uint32_t buckets, const std::vector<float>& terrain) {
  release();
  if (!terrain.empty()) {
    terrainGrid = allocate<float>(terrain.size());
    toGpu(terrainGrid, terrain.data(), terrain.size());
  }
  size_t n = host.count;
  tableSize = buckets;
  water.count = host.count;
  water.x = allocate<F3>(n);
  water.v = allocate<F3>(n);
  water.p = allocate<F3>(n);
  water.dp = allocate<F3>(n);
  water.vNew = allocate<F3>(n);
  water.lambda = allocate<float>(n);
  water.density = allocate<float>(n);
  water.state = allocate<uint8_t>(n);
  water.bucket = allocate<uint32_t>(n);
  water.sorted = allocate<int>(n);
  water.bucketStart = allocate<int>(buckets);
  water.bucketEnd = allocate<int>(buckets);
  water.neighbourCount = allocate<int>(n);
  water.neighbours = allocate<int>(n * kMaxNeighbours);
  water.wallCount = allocate<int>(n);
  water.walls = allocate<int>(n * kMaxNeighbours);
  water.bodyCount = allocate<int>(n);
  water.bodyNeighbours = allocate<int>(n * kMaxNeighbours);
  sortKeys = allocate<uint32_t>(n);
  water.mass = allocate<float>(n);
  water.diameter = allocate<float>(n);
  water.energy = allocate<float>(n);
  water.area = allocate<float>(n);
  water.impact = allocate<float>(n);
  water.normal = allocate<F3>(n);
  water.tension = allocate<F3>(n);
  water.denseTime = allocate<float>(n);
  water.partner = allocate<int>(n);
  water.deposit = allocate<long long>(4 * n);
  freeList = allocate<int>(n);
  freeTaken = allocate<int>(1);
  toGpu(water.mass, host.mass, n);
  toGpu(water.diameter, host.diameter, n);
  toGpu(water.energy, host.energy, n);
  toGpu(water.area, host.area, n);
  toGpu(water.impact, host.impact, n);
  toGpu(water.normal, host.normal, n);
  toGpu(water.tension, host.tension, n);
  toGpu(water.denseTime, host.denseTime, n);
  toGpu(water.partner, host.partner, n);
  toGpu(water.deposit, host.deposit, 4 * n);
  toGpu(water.lambda, host.lambda, n);
  toGpu(water.x, host.x, n);
  toGpu(water.v, host.v, n);
  toGpu(water.p, host.p, n);
  toGpu(water.vNew, host.vNew, n);
  toGpu(water.density, host.density, n);
  toGpu(water.state, host.state, n);

  wallCount = hostWall.count;
  wallX = allocate<F3>(wallCount);
  wallStart = allocate<int>(buckets);
  wallEnd = allocate<int>(buckets);
  toGpu(wallX, hostWall.x, wallCount);
  toGpu(wallStart, hostWall.bucketStart, buckets);
  toGpu(wallEnd, hostWall.bucketEnd, buckets);

  size_t nb = hostBodies.particleCount;
  bodies.count = hostBodies.count;
  bodies.particleCount = hostBodies.particleCount;
  bodies.body = allocate<RigidBody>(kMaxBodies);
  F3* local = allocate<F3>(nb);
  int* owner = allocate<int>(nb);
  float* weight = allocate<float>(nb);
  float* reach = allocate<float>(nb);
  toGpu(local, hostBodies.local, nb);
  toGpu(owner, hostBodies.owner, nb);
  toGpu(weight, hostBodies.weight, nb);
  toGpu(reach, hostBodies.reach, nb);
  bodies.local = local;
  bodies.owner = owner;
  bodies.weight = weight;
  bodies.reach = reach;
  bodies.x = allocate<F3>(nb);
  bodies.reaction = allocate<long long>(3 * nb);
  bodies.bucket = allocate<uint32_t>(nb);
  bodies.sorted = allocate<int>(nb);
  bodies.bucketStart = allocate<int>(buckets);
  bodies.bucketEnd = allocate<int>(buckets);
  bodySortKeys = allocate<uint32_t>(nb);
  check(cudaMemset(bodies.bucketStart, 0xff, buckets * sizeof(int)), "reset body grid");  // -1 = empty
}

void FluidGpu::step(const Params& hostParams, int iterations, RigidBody* rigid, int rigidCount, const F3* bodyX,
                    long long* reaction) {
  Params c = hostParams;
  c.heightfield = terrainGrid;
  if (c.drainBudget) {  // the kernels count down a copy in GPU memory
    if (!drainBudget) drainBudget = allocate<int>(1);
    toGpu(drainBudget, c.drainBudget, 1);
    c.drainBudget = drainBudget;
  }
  double* hostLedger = c.ledger;
  if (hostLedger) {
    if (!ledger) ledger = allocate<double>(kLedgerSize);
    check(cudaMemset(ledger, 0, kLedgerSize * sizeof(double)), "reset ledger");
    c.ledger = ledger;
  }
  if (rigidCount != bodies.count) throw std::runtime_error("FluidGpu: body count changed without upload");
  int n = water.count, b = blocks(n), nb = bodies.particleCount, bb = blocks(nb);
  Wall wall{wallCount, wallX, wallStart, wallEnd};
  toGpu(bodies.body, rigid, rigidCount);
  if (bodyX) toGpu(bodies.x, bodyX, nb);  // deformable particles, placed by the host
  if (reaction) check(cudaMemset(bodies.reaction, 0, 3 * nb * sizeof(long long)), "reset reactions");

  // 0 body particles at the predicted pose, sorted into their own grid
  if (nb > 0) {
    placeBodyKernel<<<bb, kThreads>>>(bodies);
    bodyBucketKernel<<<bb, kThreads>>>(bodies, c);
    check(cudaMemcpy(bodySortKeys, bodies.bucket, nb * sizeof(uint32_t), cudaMemcpyDeviceToDevice), "copy body keys");
    thrust::sort_by_key(thrust::device, bodySortKeys, bodySortKeys + nb, bodies.sorted);
    check(cudaMemset(bodies.bucketStart, 0xff, tableSize * sizeof(int)), "reset body grid");
    bodyRangeKernel<<<bb, kThreads>>>(bodies);
  }

  predictKernel<<<b, kThreads>>>(water, c);  // 1, 2 gravity, predicted position
  bucketKernel<<<b, kThreads>>>(water, c);   // 3 spatial cell keys

  // 4 spatial grid: sort particle indices by bucket, then mark each bucket's range.
  check(cudaMemcpy(sortKeys, water.bucket, n * sizeof(uint32_t), cudaMemcpyDeviceToDevice), "copy keys");
  thrust::sort_by_key(thrust::device, sortKeys, sortKeys + n, water.sorted);
  check(cudaMemset(water.bucketStart, 0xff, tableSize * sizeof(int)), "reset grid");  // -1 = empty
  rangeKernel<<<b, kThreads>>>(water);

  neighbourKernel<<<b, kThreads>>>(water, wall, bodies, c);  // 5 neighbour lists
  for (int iteration = 0; iteration < iterations; ++iteration) {
    c.firstIteration = iteration == 0;
    lambdaKernel<<<b, kThreads>>>(water, wall, bodies, c);      // 6 densities and lambda
    correctionKernel<<<b, kThreads>>>(water, wall, bodies, c);  // 7 PBF corrections
    applyKernel<<<b, kThreads>>>(water, bodies, c);             // 8 basin and body collisions
    if (bodies.count == 0) continue;
    updateBodyKernel<<<1, kMaxBodies>>>(bodies, c);              // 8a bodies take the reaction
    placeBodyKernel<<<bb, kThreads>>>(bodies);
    collideBodyKernel<<<bb, kThreads>>>(bodies, c);              // 8b bodies against the basin
    updateBodyKernel<<<1, kMaxBodies>>>(bodies, c);
    placeBodyKernel<<<bb, kThreads>>>(bodies);
  }
  velocityKernel<<<b, kThreads>>>(water, c);   // 9 velocities
  viscosityKernel<<<b, kThreads>>>(water, c);  // 10 XSPH viscosity
  commitKernel<<<b, kThreads>>>(water, c);     // 11 commit, drain
  if (c.spray) {
    normalKernel<<<b, kThreads>>>(water, wall, bodies, c);  // S1 grad c, exposed area
    surfaceKernel<<<b, kThreads>>>(water, c);               // S2 surface tension, compression
    int* last = thrust::copy_if(thrust::device, thrust::counting_iterator<int>(0), thrust::counting_iterator<int>(n),
                                freeList, IsFree{water.state});
    c.freeList = freeList;
    c.freeCount = freeCount = int(last - freeList);
    c.freeTaken = freeTaken;
    check(cudaMemset(freeTaken, 0, sizeof(int)), "reset free slots");
    detachKernel<<<b, kThreads>>>(water, c);   // S3 liquid -> spray
    gatherKernel<<<b, kThreads>>>(water, c);   // S4a neighbourhood of each parcel
    parcelKernel<<<b, kThreads>>>(water, c);   // S4b deposit, return, breakup
    partnerKernel<<<b, kThreads>>>(water, c);  // S5
    pairKernel<<<b, kThreads>>>(water, c);     // S6 merge or coalesce
    depositKernel<<<b, kThreads>>>(water, c);  // S7 deposits, heavy liquid splits
  }
  check(cudaGetLastError(), "kernel launch");
  if (hostLedger) {
    double sums[kLedgerSize];
    toHost(sums, ledger, kLedgerSize);
    for (int k = 0; k < kLedgerSize; ++k) hostLedger[k] += sums[k];
  }
  toHost(rigid, bodies.body, rigidCount);
  if (reaction) toHost(reaction, bodies.reaction, 3 * size_t(nb));
}

int FluidGpu::slotsTaken() const {
  if (!freeTaken) return 0;
  int taken = 0;
  toHost(&taken, freeTaken, 1);
  return taken < freeCount ? taken : freeCount;
}

void FluidGpu::downloadState(uint8_t* state) const { toHost(state, water.state, water.count); }

void FluidGpu::downloadParticles(const Water& host) const {
  toHost(host.x, water.x, water.count);
  toHost(host.v, water.v, water.count);
  toHost(host.density, water.density, water.count);
  toHost(host.state, water.state, water.count);
  toHost(host.mass, water.mass, water.count);
  toHost(host.diameter, water.diameter, water.count);
  toHost(host.energy, water.energy, water.count);
  toHost(host.area, water.area, water.count);
  toHost(host.impact, water.impact, water.count);
  toHost(host.tension, water.tension, water.count);
}

void FluidGpu::downloadNeighbours(const Water& host) const {
  toHost(host.neighbourCount, water.neighbourCount, water.count);
  toHost(host.neighbours, water.neighbours, size_t(water.count) * kMaxNeighbours);
}

namespace {
// Respawned particle k goes to slot indices[k] with its position and velocity, active again.
__global__ void respawnKernel(Water w, int count, const int* indices, const F3* positions, const F3* velocities) {
  int k = threadIndex();
  if (k >= count) return;
  int i = indices[k];
  w.x[i] = w.p[i] = positions[k];
  w.v[i] = w.vNew[i] = velocities[k];
  w.state[i] = kActive;
}
}  // namespace

void FluidGpu::uploadParticles(const std::vector<int>& indices, const std::vector<F3>& positions,
                               const std::vector<F3>& velocities) {
  int count = int(indices.size());
  if (count == 0) return;
  // One buffer: indices, then positions, then velocities.
  size_t bytes = count * (sizeof(int) + 2 * sizeof(F3));
  std::vector<char> host(bytes);
  std::memcpy(host.data(), indices.data(), count * sizeof(int));
  std::memcpy(host.data() + count * sizeof(int), positions.data(), count * sizeof(F3));
  std::memcpy(host.data() + count * (sizeof(int) + sizeof(F3)), velocities.data(), count * sizeof(F3));
  if (bytes > respawnBytes) {
    cudaFree(respawnBuffer);
    respawnBuffer = allocate<char>(bytes);
    respawnBytes = bytes;
  }
  char* gpu = respawnBuffer;
  toGpu(gpu, host.data(), bytes);
  const int* gi = reinterpret_cast<const int*>(gpu);
  const F3* gx = reinterpret_cast<const F3*>(gpu + count * sizeof(int));
  const F3* gv = reinterpret_cast<const F3*>(gpu + count * (sizeof(int) + sizeof(F3)));
  respawnKernel<<<blocks(count), kThreads>>>(water, count, gi, gx, gv);
  check(cudaGetLastError(), "respawn kernel");  // the next upload waits for this kernel (same stream)
}
}  // namespace fft
