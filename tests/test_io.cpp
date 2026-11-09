#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <filesystem>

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
  fs::remove_all(runs);

  // 6. Unfinished solvers refuse to run instead of faking results.
  require(throws([&] { fft::Simulation sim(scene, "fluid"); }), "Unimplemented fluid solver must not run");
  scene.bodies[0].material = "water";
  require(throws([&] { fft::Simulation sim(scene); }), "Body with fluid material must not run silently");
}
