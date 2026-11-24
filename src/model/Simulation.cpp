#include "fft/model/Simulation.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/interactions/FruitInteraction.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <cmath>
#include <set>
#include <stdexcept>
namespace fft {
Simulation::Simulation(Scene s, std::string m) : world(std::move(s)), module(std::move(m)) {
  world.validate();
  static const std::set<std::string> modules = {"all", "rigid", "fly", "fruit", "fluid", "deformable"};
  if (!modules.contains(module)) throw std::runtime_error("Unknown module: " + module);

  // A body's rigid material overrides its own friction and restitution.
  for (auto& b : world.bodies) {
    if (b.material.empty()) continue;
    if (auto* rigid = std::get_if<RigidMaterial>(&world.materials.at(b.material))) {
      b.friction = rigid->friction;
      b.static_friction = rigid->static_friction;
      b.restitution = rigid->restitution;
      b.rolling_resistance = rigid->rolling_resistance;
    }
  }

  // Unfinished engines fail loudly instead of silently producing fake physics.
  if (module == "fluid" || world.uses<FluidMaterial>()) FluidSolver{}.step(world, 0);
  if (module == "deformable" || world.uses<DeformableMaterial>()) DeformableSolver{}.step(world, 0);
}

void Simulation::step() {
  const double dt = world.timestep;  // never shortened: every step has the same length
  if ((module == "all" || module == "fly") && world.enable_fly) FlyController{}.step(world, dt);
  rigidSolver.step(world, dt);  // always runs
  if ((module == "all" || module == "fruit") && world.enable_biting) FruitInteraction{}.step(world, dt);
  ++steps;
}

// The output frames (fps) never change the physics step. A frame at time `seconds` shows
// the state after the whole number of steps whose time is closest to it. If a frame lies
// between two steps it may show a state up to half a timestep early or late, and with
// timestep > 1/fps some consecutive frames show the same step.
void Simulation::advanceTo(double seconds) {
  long target = std::lround(seconds / world.timestep);
  while (steps < target) step();
}
}
