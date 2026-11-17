#pragma once
#include "fft/interactions/DeformableContact.hpp"
#include "fft/materials/HyperelasticMaterial.hpp"
#include "fft/model/DeformableBody.hpp"
#include "fft/solvers/TledKernels.hpp"
#include <memory>
#include <vector>
namespace fft {
class TledGpu;

// Total Lagrangian explicit dynamics (TLED) FEM of NiftySim (Johnsen, Taylor et al., Int J CARS
// 2015): a geometrically and materially nonlinear alternative to the corotational implicit
// DeformableSolver for the same DeformableBody. One explicit step (the paper's Algorithm 1):
//
//  1. Per element (reference shape-function derivatives precomputed once, total Lagrangian):
//     F = I + sum U_i dh_i, second Piola-Kirchhoff stress S of the hyperelastic or
//     visco-hyperelastic model (HyperelasticMaterial), element forces f = V dh S F^T. The
//     linear tet uses F as is; the nodal-averaged pressure tet (default, Joldes et al. 2009,
//     against volumetric locking) replaces its volume change by the average of nodal J values.
//  2. Per node: R_eff = M g + external loads - R_int, then the explicit central difference or
//     explicit Newmark update with lumped mass M and damping D = alpha_D M
//     (alpha_D = DeformableMaterial::mass_damping; stiffness damping is not part of TLED).
//  3. Contacts by prediction-correction: a predicted vertex position inside an obstacle (gap
//     g < 0, master normal n) gets the explicit Lagrange-multiplier response force of Heinstein
//     et al. (eq. 23), f_s = -n beta_s m_s g / dt^2 with beta_s = m_m / (m_s + m_m) (m_m: the
//     obstacle's mass along n, infinite for the ground, boxes and plates, so beta_s = 1 and the
//     correction is the paper's -g n of eq. 22), applied by a second evaluation of the update
//     formula. A rigid body receives -f_s dt. Coulomb friction (mu = DeformableMaterial::friction)
//     is added the same way (the paper names friction for its mesh contacts without formulas).
//  4. Dirichlet constraints (fix) are substituted at the end of the step.
//
// Explicit integration is only stable below the critical timestep (about the smallest element
// altitude divided by the dilatational wave speed); step() splits dt into equal substeps below
// timestepSafety times that estimate. Elastoplasticity (yield_strength) is not part of TLED:
// the solver refuses plastic materials instead of ignoring the yield strength.
//
// Device::Gpu runs steps 1-2 as CUDA kernels in float with the paper's GPU layout (one thread
// per element writing its own force slots, one thread per node gathering them; no atomics);
// contacts and constraints stay on the CPU (shared with the CPU path).
class TledSolver {
 public:
  enum class Element { LinearTet, AveragedPressureTet };
  enum class Integrator { CentralDifference, ExplicitNewmark };
  enum class Device { Cpu, Gpu };
  struct Options {
    HyperelasticMaterial material;
    Element element = Element::AveragedPressureTet;
    Integrator integrator = Integrator::CentralDifference;
    Device device = Device::Cpu;
    double timestepSafety = .5;  // substeps stay below this fraction of the critical timestep
  };

  static bool gpuAvailable();
  TledSolver(const DeformableBody& body, const Options& options);
  ~TledSolver();
  TledSolver(const TledSolver&) = delete;
  TledSolver& operator=(const TledSolver&) = delete;

  const Options& options() const { return opts; }
  // Live change of the options (keeps the viscous state when the Prony terms keep their number).
  void setOptions(const Options& options);

  double criticalTimestep(const DeformableBody& body) const;  // s, estimate
  int substeps(const DeformableBody& body, double dt) const;  // equal explicit steps for dt

  // Advances by dt in substeps(dt) explicit steps. externalForces: one per vertex (N) or empty.
  void step(DeformableBody& body, double dt, const Vec3& gravity, const std::vector<Vec3>& externalForces = {},
            DeformableContact* contacts = nullptr);
  // One explicit step of exactly dt (the caller keeps dt below the critical timestep).
  void substep(DeformableBody& body, double dt, const Vec3& gravity, const std::vector<Vec3>& externalForces = {},
               DeformableContact* contacts = nullptr);

  // Dirichlet boundary conditions: coordinate `axis` of the vertex stays at `position`.
  void fix(size_t vertex, int axis, double position);
  void releaseAll();
  void resetViscousState();

  // Diagnostics at the current positions (no state is advanced).
  std::vector<Vec3> internalForces(const DeformableBody& body) const;   // R_int per vertex, N
  double strainEnergy(const DeformableBody& body) const;                // J, elastic part sum V Psi(F)
  Eigen::Matrix3d secondPiola(const DeformableBody& body, size_t tet) const;   // S, Pa (viscous state included)
  Eigen::Matrix3d cauchyStress(const DeformableBody& body, size_t tet) const;  // J^-1 F S F^T, Pa
  std::vector<double> vonMises(const DeformableBody& body) const;       // per tet, Pa

  tled::Material<double> kernelMaterial(const DeformableMaterial& elastic) const;

 private:
  tled::Mesh<double> mesh() const;
  void averagedJacobians(const double* x, std::vector<double>& elementJ, std::vector<double>& nodeJ) const;
  tled::M3<double> modifiedF(const DeformableBody& body, size_t tet, const std::vector<double>* nodeJ) const;
  void syncViscousState() const;

  Options opts;
  size_t nodes = 0, elements = 0;
  std::vector<int> tets, nodeStart, nodeElements;  // look-up tables of the paper's Fig. 6
  std::vector<double> dh, volume, nodeVolume, altitude;
  mutable std::vector<double> visco;               // viscous state q, 9 per Prony term per element
  std::vector<double> acceleration;                // U''_n-1 (explicit Newmark), 3 per node
  std::vector<double> forces, elementJ, nodeJ;     // work arrays
  std::vector<char> fixed;                         // 3 per node
  std::vector<double> fixedPosition;
  std::unique_ptr<TledGpu> gpu;
  mutable bool viscoOnGpu = false;                 // the GPU holds the newer viscous state
};
}
