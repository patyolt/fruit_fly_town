#pragma once
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/model/Body.hpp"
#include <vector>
namespace fft {

// Constitutive model of the TLED solver (TledSolver), the hyperelastic and visco-hyperelastic
// models of NiftySim (Johnsen et al. 2015, appendix). The initial shear modulus mu and bulk
// modulus kappa come from the body's DeformableMaterial (Young's modulus E, Poisson ratio nu):
// mu = E / (2 (1 + nu)), kappa = E / (3 (1 - 2 nu)); density and alpha_D (mass_damping) too.
//
//   neo-Hookean               Psi = mu/2 (I1b - 3) + kappa/2 (J - 1)^2
//   polynomial (N = 2)        Psi = sum_{i+j=1..2} C_ij (I1b - 3)^i (I2b - 3)^j + sum_i 1/D_i (J - 1)^2i,
//                             C10 = mu/2 - C01 (so mu = 2 (C10 + C01)), D1 = 2/kappa
//   Arruda-Boyce              Psi = mu sum_{i=1..5} C_i / lambda_m^(2i-2) (I1b^i - 3^i)
//                                   + kappa/2 ((J^2 - 1)/2 - ln J)
//                             (as in the paper's eq. 34; its small-strain shear modulus is
//                             mu (1 + 3/(5 lambda_m^2) + ...), slightly above mu)
//   transversely isotropic    Psi = mu/2 (I1b - 3) + eta/2 (I4b - 1)^2 + kappa/2 (J - 1)^2
//
// Visco-hyperelasticity (neo-Hookean and transversely isotropic in NiftySim; here any model):
// Prony series alpha(t) = alpha_inf + sum alpha_i exp(-t/tau_i), alpha_inf = 1 - sum alpha_i,
// one for the isochoric and one for the volumetric stress.
struct HyperelasticMaterial {
  enum class Model { NeoHookean, Polynomial, ArrudaBoyce, TransverselyIsotropic };
  struct PronyTerm {
    double alpha = 0;  // relative stiffness that relaxes, in (0, 1)
    double tau = 0;    // s, relaxation time
  };
  static constexpr int kMaxPronyTerms = 2;

  Model model = Model::NeoHookean;
  double c01 = 0, c20 = 0, c11 = 0, c02 = 0;  // Pa, polynomial
  double d2 = 0;                              // 1/Pa, polynomial: second volumetric term (0 = none)
  double locking_stretch = 3;                 // Arruda-Boyce lambda_m (> 1)
  double fibre_stiffness = 0;                 // Pa, eta of the transversely isotropic model
  Vec3 fibre_direction = Vec3::UnitZ();       // a0, the preferred direction (reference frame)
  std::vector<PronyTerm> isochoric_relaxation, volumetric_relaxation;  // at most 2 terms each

  // Throws std::runtime_error with the reason if the parameters cannot be used with `elastic`.
  void validate(const DeformableMaterial& elastic) const;
  static const char* name(Model model);
};
}
