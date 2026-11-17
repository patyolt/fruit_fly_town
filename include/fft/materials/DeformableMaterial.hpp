#pragma once
namespace fft {
// Corotational linear-elastic FEM material with optional J2 (von Mises) plasticity, for
// deformable fruit (DeformableSolver). SI units: kg/m^3, Pa, s.
struct DeformableMaterial {
  double density = 1000;        // kg/m^3
  double youngs_modulus = 2e5;  // Pa, E: stiffness
  double poisson_ratio = .3;    // nu in [0, 0.5): compressibility (0.5 would be incompressible)
  double damping = .005;        // s, stiffness-proportional Rayleigh damping (beta): C = alpha M + beta K
  double mass_damping = 0;      // 1/s, mass-proportional Rayleigh damping (alpha)
  double yield_strength = 0;    // Pa, von Mises yield stress; 0 = purely elastic (no plasticity)
  double hardening = 0;         // Pa, linear isotropic hardening modulus H: yield = yield_strength + H * plastic strain
  double friction = .5;         // Coulomb friction coefficient at contacts

  bool valid() const;
  bool plastic() const { return yield_strength > 0; }
  double lameMu() const;      // shear modulus
  double lameLambda() const;  // first Lame parameter
};
}
