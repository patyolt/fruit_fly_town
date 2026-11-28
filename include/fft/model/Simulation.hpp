#pragma once
#include "fft/model/Scene.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <string>
namespace fft {
// Runs the engines on its own copy of the scene, always in equal steps of world.timestep.
// module: all | rigid | fly | fruit | fluid | deformable. Rigid motion always runs;
// fly/fruit add their engine on top so each can be tested on its own.
class Simulation {
 public:
  explicit Simulation(Scene scene, std::string module = "all");

  void step();                    // exactly one physics step of world.timestep
  void advanceTo(double seconds); // whole steps until the step nearest to `seconds`
  double time() const { return steps * world.timestep; }  // simulated time so far

  Scene world;
  std::string module;
  long steps = 0;  // physics steps taken
  RigidBodySolver rigidSolver;  // keeps last step's contacts (warm starting)
  FlyController flies;          // keeps what each fly saw and its controller state
};
}
