#pragma once
#include "fft/model/Scene.hpp"
#include <nlohmann/json.hpp>
#include <string>
namespace fft {
Scene parseScene(const nlohmann::json&);
nlohmann::json sceneToJson(const Scene&);
Scene loadScene(const std::string& path);
void saveScene(const Scene&, const std::string& path);
nlohmann::json snapshot(const Scene&, int frame);              // one animation frame
void simulateToFile(const Scene&, const std::string& output, const std::string& module = "all");  // whole animation
}
