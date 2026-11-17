#pragma once
#include "fft/interactions/DeformableContact.hpp"
#include "fft/model/DeformableBody.hpp"
#include "fft/model/Scene.hpp"
#include <vector>
namespace fft {

// Corotational linear tetrahedral FEM with implicit (backward Euler) time integration,
// optional J2 plasticity and contacts as velocity constraints. One step of exactly dt seconds:
//
//  1. Per tet: deformation gradient F = D_s D_m^-1, rotation R from its polar decomposition,
//     corotated strain eps = B (R^T x - X). Linear elasticity in the rotated frame, so a
//     rotating body has no artificial stress (Mueller & Gross 2004).
//  2. Plasticity (yield_strength > 0): von Mises yield f = sigma_vm - (sigma_y + H alpha);
//     beyond it, radial return moves the deviatoric excess into the plastic strain eps_p
//     (alpha grows with linear isotropic hardening H). The stress uses eps - eps_p, so
//     unloading leaves a permanent deformation.
//  3. Element stiffness K_e = V B^T E B, rotated K'_e = R K_e R^T, elastic force
//     f_e = -R K_e (R^T x - X) + R V B^T E eps_p, assembled into a sparse global K.
//  4. M dv/dt + C v + K u = f_ext with Rayleigh damping C = alpha M + beta K and lumped M:
//     (M + dt C + dt^2 K) v' = M v + dt (f_elastic + f_ext + M g), x' = x + dt v'
//     (one linearised backward Euler step, R fixed during the step).
//  5. Contacts (if given): a vertex whose new position would lie inside an obstacle gets the
//     constraint v' . n = (s - x) . n / dt that puts it exactly on the surface point s. The
//     system is solved with these constraints by the modified (filtered) preconditioned
//     conjugate gradient of Baraff & Witkin (1998). A new contact first sticks (all three
//     velocity components fixed to the obstacle's: static friction); if its tangential
//     impulse exceeds mu times the normal impulse it slides (normal component only, kinetic
//     Coulomb friction applied after the solve); a constraint that would pull is released.
//     The solve is repeated until this active set no longer changes. The contact impulses
//     (residual A v' - b) are reported to DeformableContact, which gives rigid bodies the
//     opposite impulse.
//
// Solving with the contacts inside the implicit step matters: projecting vertices out of the
// ground after an unconstrained implicit solve leaves a false equilibrium in which the whole
// body is squashed, because the solve lets the free vertices follow the contact vertices into
// the ground.
class DeformableSolver {
 public:
  // externalForces: one per vertex (N), or empty. contacts: may be null (free flight).
  void step(DeformableBody& body, double dt, const Vec3& gravity, const std::vector<Vec3>& externalForces = {},
            DeformableContact* contacts = nullptr) const;

  // Elastic forces at the current positions (no plasticity update), N per vertex.
  static std::vector<Vec3> elasticForces(const DeformableBody& body);

  // Return mapping of every tet at the current positions; returns how many tets yielded.
  static int updatePlasticity(DeformableBody& body);

  // Deformable bodies are not part of the fft_app scene yet (use fft_deform): throws.
  void step(Scene& scene, double dt) const;
};
}
