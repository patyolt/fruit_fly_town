#include "fft/model/Simulation.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/interactions/FruitInteraction.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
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
      b.restitution = rigid->restitution;
    }
  }

  // Unfinished engines fail loudly instead of silently producing fake physics.
  if (module == "fluid" || world.uses<FluidMaterial>()) FluidSolver{}.step(world, 0);
  if (module == "deformable" || world.uses<DeformableMaterial>()) DeformableSolver{}.step(world, 0);
}

void Simulation::advance(double duration) {
  bool runFly = (module == "all" || module == "fly") && world.enable_fly;
  bool runFruit = (module == "all" || module == "fruit") && world.enable_biting;

  for (double t = 0; t < duration - 1e-12;) {
    double dt = std::min(world.timestep, duration - t);  // last substep may be shorter
    if (runFly) FlyController{}.step(world, dt);
    RigidBodySolver{}.step(world, dt);                   // always runs
    if (runFruit) FruitInteraction{}.step(world, dt);
    t += dt;
  }
}
}
