#include "fft/model/Simulation.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/interactions/FruitInteraction.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
#include <stdexcept>
namespace fft {
Simulation::Simulation(Scene s, std::string m) : world(std::move(s)), module(std::move(m)) {
  world.validate();
  if (module != "all" && module != "rigid" && module != "fly" && module != "fruit" && module != "fluid" && module != "deformable")
    throw std::runtime_error("Unknown module: " + module);
  // A body's rigid material overrides its own friction/restitution.
  for (auto& b : world.bodies)
    if (auto* r = b.material.empty() ? nullptr : std::get_if<RigidMaterial>(&world.materials.at(b.material))) {
      b.friction = r->friction;
      b.restitution = r->restitution;
    }
  // Unfinished engines fail loudly instead of silently producing fake physics.
  if (module == "fluid" || world.uses<FluidMaterial>()) FluidSolver{}.step(world, 0);
  if (module == "deformable" || world.uses<DeformableMaterial>()) DeformableSolver{}.step(world, 0);
}
void Simulation::advance(double duration) {
  bool fly = (module == "all" || module == "fly") && world.enable_fly;
  bool fruit = (module == "all" || module == "fruit") && world.enable_biting;
  for (double t = 0; t < duration - 1e-12;) {
    double dt = std::min(world.timestep, duration - t);
    if (fly) FlyController{}.step(world, dt);
    RigidBodySolver{}.step(world, dt);
    if (fruit) FruitInteraction{}.step(world, dt);
    t += dt;
  }
}
}
