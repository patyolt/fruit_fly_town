#include "fft/model/Simulation.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/interactions/FruitInteraction.hpp"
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

  // A body with a spawn time is out of the simulation until then (step 7).
  // Flies wait until Scene::fly_start_time in the same way, but stay drawn (Body::waiting).
  for (size_t i = 0; i < world.bodies.size(); ++i) {
    Body& b = world.bodies[i];
    bool waits = b.kind == "fly" && !b.fixed && world.fly_start_time > b.spawn_time;
    if (b.spawn_time <= 0 && !waits) continue;
    pending.emplace_back(i, b);
    if (waits) pending.back().second.spawn_time = world.fly_start_time, b.waiting = b.spawn_time <= 0;
    b.removed = true;
  }

  if (module == "all" || module == "deformable") {
    soft = std::make_unique<SoftFruits>(world);
    if (soft->fruits.empty()) soft.reset();
  }
  if (world.water && (module == "all" || module == "fluid")) {
    water = std::make_unique<SceneWater>(world, soft.get());
    for (Body& b : SceneWater::basinBodies(*world.water)) world.bodies.push_back(b);
  }
}

void Simulation::step() {
  const double dt = world.timestep;  // never shortened: every step has the same length
  if ((module == "all" || module == "fly") && world.enable_fly) flies.step(world, dt);
  for (int k = 0; k < world.rigid_substeps; ++k) rigidSolver.step(world, dt / world.rigid_substeps);  // always runs
  if (soft) soft->step(world, water ? water->setup.solids : std::vector<SolidBox>{}, dt);
  if (water) water->step(world, soft.get(), dt);
  if ((module == "all" || module == "fruit") && world.enable_biting) {
    std::vector<double> before;
    if (soft)
      for (const auto& f : soft->fruits) before.push_back(f.radius);
    FruitInteraction{}.step(world, dt);
    if (soft) {
      // Bitten soft fruit: the water's particles on it scale with the mesh; eaten ones leave.
      for (size_t k = 0; k < soft->fruits.size(); ++k) {
        const Body& b = world.bodies[soft->fruits[k].body];
        if (water && !b.removed && b.radius < before[k] - 1e-12) water->scaleFruit(k, b.radius / before[k]);
      }
      std::vector<size_t> eaten = soft->followBites(world);
      if (water)
        for (auto it = eaten.rbegin(); it != eaten.rend(); ++it) water->removeFruit(*it);
    }
  }
  if (soft) soft->updateStandIns(world);
  ++steps;
  for (auto it = pending.begin(); it != pending.end();)
    if (time() >= it->second.spawn_time - 1e-9) spawn(it->first, it->second), it = pending.erase(it);
    else ++it;
}

// The body appears as it is in the scene. A soft fruit gets its mesh now (and SoftFruits, if
// it is the first one) and is coupled with the water from now on.
void Simulation::spawn(size_t i, const Body& body) {
  double own = world.bodies[i].spawn_time;  // a waiting fly keeps its own spawn time (pending holds the start time)
  world.bodies[i] = body;
  world.bodies[i].spawn_time = own;
  if (module != "all" && module != "deformable") return;
  bool created = !soft;
  if (created) soft = std::make_unique<SoftFruits>(world);  // no other soft fruit is in the simulation
  else soft->add(world, i);
  if (soft->fruits.empty() || soft->fruits.back().body != i) {  // not a soft fruit
    if (created) soft.reset();
    return;
  }
  soft->updateStandIns(world);
  if (water) water->addFruit(soft->fruits.back().mesh);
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
