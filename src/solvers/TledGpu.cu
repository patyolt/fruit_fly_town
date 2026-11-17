// CUDA version of the TLED element and node loops (TledKernels.hpp): one thread per element
// for the deformation, stress and element forces (written to the element's own buffer slots),
// one thread per node for the gather and the explicit update. Kernel launches on the same
// stream run one after another, so no thread ever waits for another within a kernel.
#include "fft/solvers/TledGpu.hpp"
#include <cuda_runtime.h>
#include <stdexcept>
#include <string>

namespace fft {
using namespace tled;

namespace {
void check(cudaError_t result, const char* what) {
  if (result != cudaSuccess) throw std::runtime_error(std::string("CUDA (TLED) ") + what + ": " + cudaGetErrorString(result));
}

template <class T>
T* allocate(size_t count) {
  T* pointer = nullptr;
  check(cudaMalloc(&pointer, count * sizeof(T) + 1), "cudaMalloc");
  return pointer;
}

template <class T>
T* copyToGpu(const T* host, size_t count) {
  T* gpu = allocate<T>(count);
  if (count > 0) check(cudaMemcpy(gpu, host, count * sizeof(T), cudaMemcpyHostToDevice), "upload");
  return gpu;
}

template <class T>
void toGpu(T* gpu, const T* host, size_t count) {
  if (count > 0) check(cudaMemcpy(gpu, host, count * sizeof(T), cudaMemcpyHostToDevice), "upload");
}

template <class T>
void toHost(T* host, const T* gpu, size_t count) {
  if (count > 0) check(cudaMemcpy(host, gpu, count * sizeof(T), cudaMemcpyDeviceToHost), "download");
}

constexpr int kThreads = 128;
int blocks(int n) { return (n + kThreads - 1) / kThreads; }
__device__ int threadIndex() { return blockIdx.x * blockDim.x + threadIdx.x; }

__global__ void jacobianKernel(Mesh<float> m, const float* x, float* elementJ) {
  int e = threadIndex();
  if (e < m.elementCount) elementJacobian(e, m, x, elementJ);
}
__global__ void nodalJacobianKernel(Mesh<float> m, const float* elementJ, float* nodeJ) {
  int n = threadIndex();
  if (n < m.nodeCount) nodalJacobian(n, m, elementJ, nodeJ);
}
__global__ void forceKernel(Mesh<float> m, const float* x, const float* nodeJ, Material<float> mat, float dt, float* visco,
                            float* forces) {
  int e = threadIndex();
  if (e < m.elementCount) elementForces(e, m, x, nodeJ, mat, dt, visco, true, forces);
}
__global__ void updateKernel(Mesh<float> m, const float* forces, const float* external, const float* mass, float alphaD,
                             float dt, bool newmark, const float* x, float* v, float* acc, float* xNew) {
  int n = threadIndex();
  if (n >= m.nodeCount) return;
  float rInt[3], rEff[3];
  gatherForce(n, m, forces, rInt);
  for (int a = 0; a < 3; ++a) rEff[a] = external[3 * n + a] - rInt[a];
  if (newmark)
    explicitNewmark(mass[n], alphaD, dt, x + 3 * n, v + 3 * n, acc + 3 * n, rEff, xNew + 3 * n);
  else
    centralDifference(mass[n], alphaD, dt, x + 3 * n, v + 3 * n, rEff, xNew + 3 * n);
}
}  // namespace

bool TledGpu::available() {
  int devices = 0;
  return cudaGetDeviceCount(&devices) == cudaSuccess && devices > 0;
}

TledGpu::TledGpu(const Mesh<float>& host) {
  mesh.elementCount = host.elementCount;
  mesh.nodeCount = host.nodeCount;
  size_t e = host.elementCount, n = host.nodeCount, entries = host.nodeStart[n];
  mesh.tets = copyToGpu(host.tets, 4 * e);
  mesh.dh = copyToGpu(host.dh, 12 * e);
  mesh.volume = copyToGpu(host.volume, e);
  mesh.nodeVolume = copyToGpu(host.nodeVolume, n);
  mesh.nodeStart = copyToGpu(host.nodeStart, n + 1);
  mesh.nodeElements = copyToGpu(host.nodeElements, 2 * entries);
  x = allocate<float>(3 * n), v = allocate<float>(3 * n), acc = allocate<float>(3 * n);
  xNew = allocate<float>(3 * n), external = allocate<float>(3 * n), mass = allocate<float>(n);
  forces = allocate<float>(12 * e), elementJ = allocate<float>(e), nodeJ = allocate<float>(n);
}

TledGpu::~TledGpu() {
  const void* buffers[] = {mesh.tets, mesh.dh,     mesh.volume, mesh.nodeVolume, mesh.nodeStart, mesh.nodeElements,
                           x,         v,           acc,         xNew,            external,       mass,
                           forces,    elementJ,    nodeJ,       visco};
  for (const void* buffer : buffers) cudaFree(const_cast<void*>(buffer));
}

void TledGpu::setViscousState(const std::vector<float>& q) {
  if (q.size() != viscoCount) {
    cudaFree(visco);
    visco = allocate<float>(q.size());
    viscoCount = q.size();
  }
  toGpu(visco, q.data(), q.size());
}

void TledGpu::viscousState(std::vector<float>& q) const {
  q.resize(viscoCount);
  toHost(q.data(), visco, viscoCount);
}

void TledGpu::predict(const Material<float>& m, float alphaD, float dt, bool averagedPressure, bool newmark,
                      const float* hostMass, const float* hostExternal, const float* hostX, float* hostV, float* hostAcc,
                      float* hostXNew) {
  if (size_t(m.viscousTerms()) * 9 * mesh.elementCount != viscoCount)
    throw std::runtime_error("TLED GPU: viscous state does not match the material");
  int n = mesh.nodeCount, e = mesh.elementCount;
  toGpu(x, hostX, 3 * n);
  toGpu(v, hostV, 3 * n);
  toGpu(acc, hostAcc, 3 * n);
  toGpu(external, hostExternal, 3 * n);
  toGpu(mass, hostMass, n);
  if (averagedPressure) {
    jacobianKernel<<<blocks(e), kThreads>>>(mesh, x, elementJ);
    nodalJacobianKernel<<<blocks(n), kThreads>>>(mesh, elementJ, nodeJ);
  }
  forceKernel<<<blocks(e), kThreads>>>(mesh, x, averagedPressure ? nodeJ : nullptr, m, dt, visco, forces);
  updateKernel<<<blocks(n), kThreads>>>(mesh, forces, external, mass, alphaD, dt, newmark, x, v, acc, xNew);
  check(cudaGetLastError(), "kernel launch");
  toHost(hostXNew, xNew, 3 * n);
  if (newmark) {
    toHost(hostV, v, 3 * n);
    toHost(hostAcc, acc, 3 * n);
  }
}
}
