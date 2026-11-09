#pragma once
#include "fft/model/Scene.hpp"
#include <nlohmann/json.hpp>
#include <string>
namespace fft {
Scene parseScene(const nlohmann::json&);
nlohmann::json sceneToJson(const Scene&);
Scene loadScene(const std::string& path);
void saveScene(const Scene&, const std::string& path);

// One animation frame; `time` is the simulated time (steps * timestep) the frame shows.
nlohmann::json snapshot(const Scene&, int frame, double time = 0);
nlohmann::json animationJson(const Scene&, const std::string& module, nlohmann::json frames);
nlohmann::json simulate(const Scene&, const std::string& module = "all");  // whole animation, frames 1..N

// Writes a run into dir: the exact input (scene.json) and its outcome (animation.json).
void writeRun(const Scene& initial, const nlohmann::json& animation, const std::string& dir);

// Saves a run into a new folder <runsDir>/<YYYY-MM-DD_HH-MM-SS>/ and returns its path.
// Never overwrites an earlier run.
std::string saveRun(const Scene& initial, const nlohmann::json& animation, const std::string& runsDir);
}
