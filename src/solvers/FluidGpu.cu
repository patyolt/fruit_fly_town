// CUDA version of the PBF step: every phase of FluidKernels.hpp runs as one kernel with one
// thread per particle. The phases are Jacobi style, so threads never wait for each other
// within a phase; kernel launches on the same stream run one after another.
#include "fft/solvers/FluidGpu.hpp"
#include <cuda_runtime.h>
#include <thrust/device_ptr.h>
#include <thrust/execution_policy.h>
#include <thrust/sort.h>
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
  check(cudaMemcpy(gpu, host, count * sizeof(T), cudaMemcpyHostToDevice), "upload");
}

template <class T>
void toHost(T* host, const T* gpu, size_t count) {
  check(cudaMemcpy(host, gpu, count * sizeof(T), cudaMemcpyDeviceToHost), "download");
}

constexpr int kThreads = 256;
int blocks(int n) { return (n + kThreads - 1) / kThreads; }

// One kernel per phase; each thread handles one particle (or one sorted slot).
__device__ int threadIndex() { return blockIdx.x * blockDim.x + threadIdx.x; }
__global__ void predictKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) predict(i, w, c); }
__global__ void bucketKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) computeBucket(i, w, c); }
__global__ void rangeKernel(Water w) { int k = threadIndex(); if (k < w.count) findBucketRange(k, w); }
__global__ void neighbourKernel(Water w, Wall wall, Params c) { int i = threadIndex(); if (i < w.count) findNeighbours(i, w, wall, c); }
__global__ void lambdaKernel(Water w, Wall wall, Params c) { int i = threadIndex(); if (i < w.count) computeLambda(i, w, wall, c); }
__global__ void correctionKernel(Water w, Wall wall, Params c) { int i = threadIndex(); if (i < w.count) computeCorrection(i, w, wall, c); }
__global__ void applyKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) applyCorrection(i, w, c); }
__global__ void velocityKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) updateVelocity(i, w, c); }
__global__ void viscosityKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) applyViscosity(i, w, c); }
__global__ void commitKernel(Water w, Params c) { int i = threadIndex(); if (i < w.count) commit(i, w, c); }
}  // namespace

bool FluidGpu::available() {
  int devices = 0;
  return cudaGetDeviceCount(&devices) == cudaSuccess && devices > 0;
}

FluidGpu::~FluidGpu() { release(); }

void FluidGpu::release() {
  void* buffers[] = {water.x,       water.v,          water.p,          water.dp,     water.vNew,  water.lambda,
                     water.density, water.state,      water.bucket,     water.sorted, water.bucketStart,
                     water.bucketEnd, water.neighbourCount, water.neighbours, water.wallCount, water.walls,
                     wallX,         wallStart,        wallEnd,          sortKeys};
  for (void* buffer : buffers) cudaFree(buffer);
  water = {};
  wallX = nullptr;
  wallStart = wallEnd = nullptr;
  sortKeys = nullptr;
}

void FluidGpu::upload(const Water& host, const Wall& hostWall, uint32_t buckets) {
  release();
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
  sortKeys = allocate<uint32_t>(n);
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
}

void FluidGpu::step(const Params& c, int iterations) {
  int n = water.count, b = blocks(n);
  Wall wall{wallCount, wallX, wallStart, wallEnd};

  predictKernel<<<b, kThreads>>>(water, c);  // 1, 2 gravity, predicted position
  bucketKernel<<<b, kThreads>>>(water, c);   // 3 spatial cell keys

  // 4 spatial grid: sort particle indices by bucket, then mark each bucket's range.
  check(cudaMemcpy(sortKeys, water.bucket, n * sizeof(uint32_t), cudaMemcpyDeviceToDevice), "copy keys");
  thrust::sort_by_key(thrust::device, sortKeys, sortKeys + n, water.sorted);
  check(cudaMemset(water.bucketStart, 0xff, tableSize * sizeof(int)), "reset grid");  // -1 = empty
  rangeKernel<<<b, kThreads>>>(water);

  neighbourKernel<<<b, kThreads>>>(water, wall, c);  // 5 neighbour lists
  for (int iteration = 0; iteration < iterations; ++iteration) {
    lambdaKernel<<<b, kThreads>>>(water, wall, c);      // 6 densities and lambda
    correctionKernel<<<b, kThreads>>>(water, wall, c);  // 7 PBF corrections
    applyKernel<<<b, kThreads>>>(water, c);             // 8 basin collisions
  }
  velocityKernel<<<b, kThreads>>>(water, c);   // 9 velocities
  viscosityKernel<<<b, kThreads>>>(water, c);  // 10 XSPH viscosity
  commitKernel<<<b, kThreads>>>(water, c);     // 11 commit, drain
  check(cudaGetLastError(), "kernel launch");
}

void FluidGpu::downloadState(uint8_t* state) const { toHost(state, water.state, water.count); }

void FluidGpu::downloadParticles(const Water& host) const {
  toHost(host.x, water.x, water.count);
  toHost(host.v, water.v, water.count);
  toHost(host.density, water.density, water.count);
  toHost(host.state, water.state, water.count);
}

void FluidGpu::downloadNeighbours(const Water& host) const {
  toHost(host.neighbourCount, water.neighbourCount, water.count);
  toHost(host.neighbours, water.neighbours, size_t(water.count) * kMaxNeighbours);
}

void FluidGpu::uploadParticle(int i, F3 position, F3 velocity) {
  uint8_t active = kActive;
  toGpu(water.x + i, &position, 1);
  toGpu(water.p + i, &position, 1);
  toGpu(water.v + i, &velocity, 1);
  toGpu(water.vNew + i, &velocity, 1);
  toGpu(water.state + i, &active, 1);
}
}  // namespace fft
