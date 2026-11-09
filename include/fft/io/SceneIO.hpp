#pragma once
#include "fft/model/Scene.hpp"
#include <nlohmann/json.hpp>
#include <string>
namespace fft {
Scene parseScene(const nlohmann::json&);
nlohmann::json sceneToJson(const Scene&);
Scene loadScene(const std::string& path);
void saveScene(const Scene&, const std::string& path);

nlohmann::json snapshot(const Scene&, int frame);  // one animation frame
nlohmann::json animationJson(const Scene&, const std::string& module, nlohmann::json frames);
nlohmann::json simulate(const Scene&, const std::string& module = "all");  // whole animation, frames 1..N

// Saves one run into a new folder <runsDir>/<YYYY-MM-DD_HH-MM-SS>/ with the exact input
// (scene.json) and its outcome (animation.json). Never overwrites an earlier run.
std::string saveRun(const Scene& initial, const nlohmann::json& animation, const std::string& runsDir);
}
