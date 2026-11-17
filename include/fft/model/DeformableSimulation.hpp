#pragma once
#include "fft/model/DeformableBody.hpp"
#include "fft/model/FluidScene.hpp"
#include "fft/model/Scene.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <memory>
namespace fft {

// A running deformable-body scene for the deformable labs (fft_deform, fft_deform_fluid) and
// their tests: one FEM body, the ground plane, static boxes, rigid bodies that touch it (e.g.
// a heavy weight) and optionally PBF water. Every step has exactly `timestep` seconds:
//
//  1. RigidBodySolver moves the rigid bodies (gravity, ground, sphere pairs).
//  2. DeformableSolver: implicit corotational FEM step of the body (gravity, elasticity,
//     plasticity, damping) with its contacts (DeformableContact: ground, static boxes and
//     two-way contacts with the rigid bodies) as constraints of the solve.
//  3. With water: the coupled PBF step, whose reaction moves the body's vertices.
class DeformableSimulation {
 public:
  DeformableSimulation(const DeformableBody& body, double timestep);

  // Basin, water block and fluid material of a fluid scene (its fountain, drain and rigid
  // bodies are not used: the drain should be plugged). The basin boxes become static
  // obstacles for the deformable body too, and the body takes part in the water's density.
  void addWater(const FluidScene& scene, FluidSolver::Device device);

  void step();
  void advanceTo(double time);  // whole steps up to the step nearest to `time`
  double time() const { return steps * timestep; }
  long stepCount() const { return steps; }

  double timestep;
  Vec3 gravity{0, 0, -9.81};
  double groundZ = 0;
  DeformableBody body;
  std::vector<SolidBox> solids;        // static obstacles
  Scene rigid;                         // rigid bodies touching the deformable (gravity, ground_z copied each step)
  bool guideRigidBodies = false;       // rigid bodies on vertical guides (see DeformableContact)
  std::unique_ptr<FluidSolver> water;  // null without water
  Vec3 rigidContactForce = Vec3::Zero();   // N, rigid bodies on the deformable in the last step
  Vec3 staticContactForce = Vec3::Zero();  // N, ground and static boxes on the deformable

 private:
  long steps = 0;
};
}
