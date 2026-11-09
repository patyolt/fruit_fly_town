#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
int main() {
  using nlohmann::json;
  json j = {{"schema_version", 1}, {"bodies", json::array({{{"id", "a"}, {"position", {0, 0, 2}}}})}};
  auto scene = fft::parseScene(j);
  require(scene.bodies.size() == 1, "Scene lost body");
  require(fft::snapshot(scene, 1)["bodies"][0]["id"] == "a", "Cache lost body ID");

  auto rejects = [](const json& bad) { try { fft::parseScene(bad); } catch (...) { return true; } return false; };
  json bad = j; bad["settings"] = {{"timestep", 0}};
  require(rejects(bad), "Zero timestep accepted");
  bad = j; bad["bodies"][0]["material"] = "missing";
  require(rejects(bad), "Unknown material accepted");

  j["physical_materials"] = {{"wood", {{"type", "RIGID"}, {"friction", .9}}}, {"water", {{"type", "FLUID"}}}};
  j["bodies"][0]["material"] = "wood";
  scene = fft::parseScene(j);
  require(scene.materials.size() == 2, "Material registry lost entry");
  require(near(fft::Simulation(scene).world.bodies[0].friction, .9), "Rigid material must set body friction");

  scene.bodies[0].shape = "box"; scene.bodies[0].size = {1, 2, 3}; scene.fps = 24;
  require(fft::sceneToJson(fft::parseScene(fft::sceneToJson(scene))) == fft::sceneToJson(scene), "Save/load round trip changed data");

  bool fails = false;
  try { fft::Simulation sim(scene, "fluid"); } catch (...) { fails = true; }
  require(fails, "Unimplemented fluid solver must not produce fake physics");
  scene.bodies[0].material = "water"; fails = false;
  try { fft::Simulation sim(scene); } catch (...) { fails = true; }
  require(fails, "Body with fluid material must not run silently");
}
