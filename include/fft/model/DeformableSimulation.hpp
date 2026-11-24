#pragma once
#include "fft/model/ContactPlate.hpp"
#include "fft/model/DeformableBody.hpp"
#include "fft/model/FluidScene.hpp"
#include "fft/model/Scene.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include "fft/solvers/TledSolver.hpp"
#include <memory>
namespace fft {

// A running deformable-body scene for the deformable labs (fft_deform, fft_deform_fluid) and
// their tests: one FEM body, the ground plane, static boxes, moving contact plates, rigid bodies
// that touch it (e.g. a heavy weight) and optionally PBF water. Every step has exactly
// `timestep` seconds:
//
//  1. RigidBodySolver moves the rigid bodies (gravity, ground, body contacts); plates move.
//  2. The body's FEM step with its contacts (DeformableContact: ground, static boxes, plates
//     and two-way contacts with the rigid bodies), by one of two solvers:
//     - DeformableSolver (default): implicit corotational linear FEM with plasticity; contacts
//       are constraints of the solve. One solve per step.
//     - TledSolver (useTled): NiftySim's total Lagrangian explicit dynamics, nonlinear
//       hyperelastic; explicit steps below the critical timestep, so steps 1-2 run as
//       `substeps()` equal substeps (rigid bodies and plates move with them).
//  3. With water: the coupled PBF step (whole timestep), whose reaction moves the body's vertices.
class DeformableSimulation {
 public:
  DeformableSimulation(const DeformableBody& body, double timestep);

  // Basin, water block and fluid material of a fluid scene (its fountain, drain and rigid
  // bodies are not used: the drain should be plugged). The basin boxes become static
  // obstacles for the deformable body too, and the body takes part in the water's density.
  void addWater(const FluidScene& scene, FluidSolver::Device device);

  // Solver choice (can change between steps; the body state carries over).
  void useTled(const TledSolver::Options& options);  // or update the TLED options
  void useCorotational();
  bool usesTled() const { return tled != nullptr; }

  void step();
  void advanceTo(double time);  // whole steps up to the step nearest to `time`
  double time() const { return steps * timestep; }
  long stepCount() const { return steps; }

  // Of the active solver's material model: elastic energy (J) and von Mises stress per tet (Pa).
  double elasticEnergy() const;
  std::vector<double> vonMises() const;

  double timestep;
  Vec3 gravity{0, 0, -9.81};
  double groundZ = 0;
  DeformableBody body;
  std::vector<SolidBox> solids;        // static obstacles
  std::vector<ContactPlate> plates;    // rigid plates with prescribed motion
  Scene rigid;                         // rigid bodies touching the deformable (gravity, ground_z copied each step)
  RigidBodySolver rigidSolver;         // keeps last substep's contacts (warm starting)
  bool guideRigidBodies = false;       // rigid bodies on vertical guides (see DeformableContact)
  std::unique_ptr<FluidSolver> water;  // null without water
  std::unique_ptr<TledSolver> tled;    // null: corotational implicit solver
  Vec3 rigidContactForce = Vec3::Zero();   // N, rigid bodies on the deformable in the last step
  Vec3 staticContactForce = Vec3::Zero();  // N, ground and static boxes on the deformable
  Vec3 plateContactForce = Vec3::Zero();   // N, plates on the deformable
  int substeps = 1;                        // FEM steps in the last step

 private:
  long steps = 0;
};
}
