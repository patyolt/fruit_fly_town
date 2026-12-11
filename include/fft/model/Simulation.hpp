#pragma once
#include "fft/agents/FlyController.hpp"
#include "fft/model/Scene.hpp"
#include "fft/model/SceneWater.hpp"
#include "fft/model/SoftFruits.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <memory>
#include <string>
#include <utility>
#include <vector>
namespace fft {
// Runs the engines on its own copy of the scene, always in equal steps of world.timestep.
// module: all | rigid | fly | fruit | fluid | deformable. Rigid motion always runs; the others
// add their engine on top so each can be tested on its own: fly = flight controllers,
// fruit = biting, fluid = the scene's water, deformable = soft fruit (FEM).
//
// One step (every part exactly world.timestep long):
//   1. flies choose their thrust (FlyController)
//   2. rigid bodies: gravity, contacts with each other, the ground and the basin's walls
//      (RigidBodySolver; the basin's boxes are added to the bodies as fixed boxes, kind "basin")
//   3. soft fruit: one FEM step each, with contacts against the ground (and the showcase
//      terrain), the basin and the rigid bodies, two-way (SoftFruits)
//   4. water: the fountain pumps, then PBF with the rigid bodies near it and the soft fruit,
//      two-way (SceneWater)
//   5. biting shrinks fruit near flies (FruitInteraction); bitten soft fruit shrinks its mesh,
//      eaten fruit leaves the simulation (and the water)
//   6. soft-fruit stand-ins follow their meshes
//   7. bodies whose spawn_time has come appear (Body::spawn_time): until then they are out of
//      the simulation (Body::removed); then they start from their scene pose and velocity, a
//      soft fruit gets its mesh (SoftFruits::add) and its water coupling only now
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
  std::unique_ptr<SoftFruits> soft;   // null without soft fruit (or another module)
  std::unique_ptr<SceneWater> water;  // null without water (or another module)

 private:
  std::vector<std::pair<size_t, Body>> pending;  // bodies waiting for their spawn_time, as in the scene
  void spawn(size_t i, const Body& body);
};
}
