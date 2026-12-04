#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <filesystem>
#include <fstream>

using nlohmann::json;
namespace fs = std::filesystem;

// True if constructing the thing throws (invalid input must be rejected, not run).
template <class F>
bool throws(F f) {
  try {
    f();
  } catch (...) {
    return true;
  }
  return false;
}

int main() {
  // 1. Minimal scene: only id and position, everything else from defaults.
  json j = {{"schema_version", 1}, {"bodies", json::array({{{"id", "a"}, {"position", {0, 0, 2}}}})}};
  auto scene = fft::parseScene(j);
  require(scene.bodies.size() == 1, "Scene lost body");
  require(fft::snapshot(scene, 1)["bodies"][0]["id"] == "a", "Animation lost body ID");

  // 2. Invalid input is rejected.
  json bad = j;
  bad["settings"] = {{"timestep", 0}};
  require(throws([&] { fft::parseScene(bad); }), "Zero timestep accepted");
  bad = j;
  bad["bodies"][0]["material"] = "missing";
  require(throws([&] { fft::parseScene(bad); }), "Unknown material accepted");

  // 3. Materials are read and a solid material sets the body's friction.
  j["physical_materials"] = {{"wood", {{"type", "RIGID"}, {"friction", .9}}}, {"water", {{"type", "FLUID"}}}};
  j["bodies"][0]["material"] = "wood";
  scene = fft::parseScene(j);
  require(scene.materials.size() == 2, "Material registry lost entry");
  require(near(fft::Simulation(scene).world.bodies[0].friction, .9), "Rigid material must set body friction");
  require(near(fft::Simulation(scene).world.bodies[0].static_friction, .9), "Without static_friction it equals friction");
  j["physical_materials"]["wood"]["static_friction"] = 1.2;
  require(near(fft::Simulation(fft::parseScene(j)).world.bodies[0].static_friction, 1.2), "Material must set static friction");
  bad = j;
  bad["bodies"][0].erase("material");
  bad["bodies"][0]["friction"] = .6;
  bad["bodies"][0]["static_friction"] = .4;
  require(throws([&] { fft::parseScene(bad); }), "static_friction < friction accepted");

  // 3b. The ground material must name a RIGID material.
  bad = j;
  bad["settings"]["ground_material"] = "missing";
  require(throws([&] { fft::parseScene(bad); }), "Unknown ground material accepted");
  bad["settings"]["ground_material"] = "water";
  require(throws([&] { fft::parseScene(bad); }), "Fluid ground material accepted");
  j["settings"]["ground_material"] = "wood";
  require(fft::parseScene(j).ground_material == "wood", "Ground material not read");
  scene = fft::parseScene(j);

  // 4. Save and load give back exactly the same scene.
  scene.bodies[0].shape = "box";
  scene.bodies[0].size = {1, 2, 3};
  scene.fps = 24;
  json saved = fft::sceneToJson(scene);
  require(fft::sceneToJson(fft::parseScene(saved)) == saved, "Save/load round trip changed data");

  // 5. Runs: every frame is simulated and each run gets its own folder.
  auto animation = fft::simulate(scene, "rigid");
  require(int(animation["frames"].size()) == scene.frames, "simulate() must return every frame");
  fs::path runs = fs::temp_directory_path() / "fft_test_runs";
  fs::remove_all(runs);
  fs::path first = fft::saveRun(scene, animation, runs.string());
  fs::path second = fft::saveRun(scene, animation, runs.string());
  require(first != second, "A new run must never overwrite an earlier one");
  require(fs::exists(first / "scene.json") && fs::exists(first / "animation.json"), "Run folder incomplete");
  require(fft::loadScene((first / "scene.json").string()).bodies.size() == scene.bodies.size(), "Run scene.json unreadable");
  // A streamed run (fft_sim) writes the same animation as simulate() + writeRun.
  fs::path streamed = fft::newRunDir(runs.string());
  fft::simulateRun(scene, "rigid", streamed.string());
  std::ifstream streamedFile(streamed / "animation.json");
  require(json::parse(streamedFile) == animation, "A streamed run must write the same animation");
  fs::remove_all(runs);

  // 6. Time stepping: every step is exactly `timestep`; each frame shows the nearest step.
  for (double timestep : {0.01, 0.05}) {  // 0.01 does not divide 1/30; 0.05 is longer than 1/30
    fft::Scene t = scene;
    t.timestep = timestep;
    t.fps = 30;
    t.frames = 31;
    json frames = fft::simulate(t, "rigid")["frames"];
    for (int k = 1; k <= t.frames; ++k) {
      double frameTime = (k - 1.0) / t.fps;
      double shown = frames[k - 1]["time"];
      double steps = shown / timestep;
      require(near(steps, std::round(steps), 1e-9), "Frame shows a time that is not a whole number of steps");
      require(std::abs(shown - frameTime) <= timestep / 2 + 1e-12, "Frame does not show the nearest step");
    }
  }
  fft::Simulation sim(scene);
  sim.advanceTo(1.0);
  require(sim.steps == std::lround(1.0 / scene.timestep) && near(sim.time(), 1.0), "advanceTo must take whole steps");

  // 7. Water is the scene's "water" section, not a body material; module "fluid" without water
  //    just runs the rigid bodies.
  require(!fft::Simulation(scene, "fluid").water, "No water section: no water");
  scene.bodies[0].material = "water";
  require(throws([&] { fft::Simulation sim(scene); }), "Body with fluid material must not run silently");

  // 8. Water and soft fruit: an inline water section and a DEFORMABLE fruit survive a save/load
  //    round trip, and the simulation builds the water, the soft fruit and the basin's walls.
  {
    fft::Scene w;
    w.timestep = 1.0 / 240;
    w.materials["flesh"] = fft::DeformableMaterial{};
    fft::Body fruit;
    fruit.id = "plum", fruit.kind = "fruit", fruit.shape = "sphere", fruit.radius = .12, fruit.material = "flesh";
    fruit.position = {0, 0, .8};
    w.bodies = {fruit};
    fft::FluidScene water;
    water.solids = {{{-.5, -.5, 0}, {.5, .5, .15}}, {{-.5, -.5, .15}, {-.4, .5, .6}}, {{.4, -.5, .15}, {.5, .5, .6}},
                    {{-.4, -.5, .15}, {.4, -.4, .6}}, {{-.4, .4, .15}, {.4, .5, .6}}};
    water.waterMin = {-.4, -.4, .15}, water.waterMax = {.4, .4, .4};
    water.fountain.enabled = false;
    water.tuning.cohesionExponent = 2;
    w.water = water;
    w.water_on_gpu = false;
    fft::Scene back = fft::parseScene(fft::sceneToJson(w));
    require(back.water && back.water->solids.size() == 5 && near(back.water->tuning.cohesionExponent, 2) &&
                !back.water->fountain.enabled && near(back.water->waterMax.z(), .4),
            "Water section must survive a round trip");
    require(std::holds_alternative<fft::DeformableMaterial>(back.materials.at("flesh")), "Deformable material must survive");
    fft::Simulation sim(back);
    require(sim.water && sim.soft && sim.soft->fruits.size() == 1, "Simulation must build the water and the soft fruit");
    int basinBoxes = 0;
    for (const auto& b : sim.world.bodies) basinBoxes += b.kind == "basin" && b.fixed;
    require(basinBoxes == 5, "The basin's boxes must be fixed rigid bodies");
    for (int n = 0; n < 48; ++n) sim.step();
    require(sim.world.bodies[0].position.allFinite() && sim.world.bodies[0].position.z() < .8, "The soft fruit must fall");
  }
}
