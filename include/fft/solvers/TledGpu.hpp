#pragma once
#include "fft/solvers/TledKernels.hpp"
#include <vector>
namespace fft {

// GPU (CUDA) part of TledSolver: the element and node loops of TledKernels.hpp in float, with
// NiftySim's layout (Fig. 6 of the paper): one thread per element writes the element's four
// nodal forces to its own slots of a buffer; one thread per node gathers them through the
// node -> (element, local vertex) look-up table and updates the node. No atomics. Only built
// with a CUDA compiler (FFT_CUDA). Free of Eigen and CUDA types so plain C++ can include it.
class TledGpu {
 public:
  static bool available();
  explicit TledGpu(const tled::Mesh<float>& mesh);  // copies the reference data to the GPU
  ~TledGpu();
  TledGpu(const TledGpu&) = delete;
  TledGpu& operator=(const TledGpu&) = delete;

  void setViscousState(const std::vector<float>& q);  // 9 per Prony term per element
  void viscousState(std::vector<float>& q) const;

  // One explicit prediction: R_eff = external - R_int, then the central difference (x, v ->
  // xNew) or explicit Newmark update (also returns the new v and acc). Arrays: 3 per node,
  // mass 1 per node. Advances the viscous state.
  void predict(const tled::Material<float>& m, float alphaD, float dt, bool averagedPressure, bool newmark,
               const float* mass, const float* external, const float* x, float* v, float* acc, float* xNew);

 private:
  tled::Mesh<float> mesh{};  // pointers into GPU memory
  float *x = nullptr, *v = nullptr, *acc = nullptr, *xNew = nullptr, *external = nullptr, *mass = nullptr;
  float *forces = nullptr, *elementJ = nullptr, *nodeJ = nullptr, *visco = nullptr;
  size_t viscoCount = 0;
};
}
