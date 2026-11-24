#pragma once
#include "fft/model/FluidScene.hpp"
#include "fft/model/FountainEmitter.hpp"
#include "fft/model/Scene.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <memory>
namespace fft {

// A running fluid scene: the water (FluidSolver), the fountain pump and the rigid spheres.
// Every step has exactly scene.timestep seconds (see step()).
class FluidSimulation {
 public:
  FluidSimulation(const FluidScene& scene, FluidSolver::Device device);

  // One physics step: kinematic bodies follow their path, RigidBodySolver moves the free ones
  // (gravity, ground, sphere pairs), the fountain pumps, then the water and the bodies
  // correct each other in the coupled fluid step.
  void step();
  // Whole steps up to the step nearest to `time` (steps are never shortened).
  void advanceTo(double time);
  double time() const { return steps * scene.timestep; }
  long stepCount() const { return steps; }

  FluidScene scene;
  std::unique_ptr<FluidSolver> solver;
  std::unique_ptr<FountainEmitter> fountain;
  Scene rigid;  // the bodies, stepped by RigidBodySolver before each fluid step
  RigidBodySolver rigidSolver;  // keeps last step's contacts (warm starting)

 private:
  long steps = 0;
};
}
