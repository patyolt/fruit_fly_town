#pragma once
#include "fft/model/Scene.hpp"
#include <nlohmann/json.hpp>
#include <string>
namespace fft {
// `directory`: where relative paths in the scene (a "water" scene file) are resolved.
Scene parseScene(const nlohmann::json&, const std::string& directory = ".");
nlohmann::json sceneToJson(const Scene&);
Scene loadScene(const std::string& path);
void saveScene(const Scene&, const std::string& path);

class Simulation;

// One animation frame; `time` is the simulated time (steps * timestep) the frame shows. The
// basin's boxes (kind "basin", generated from the water section) are left out.
nlohmann::json snapshot(const Scene&, int frame, double time = 0);
// The same for a running simulation, plus the soft fruits' mesh vertices ("soft").
nlohmann::json snapshot(const Simulation&, int frame);
nlohmann::json animationJson(const Scene&, const std::string& module, nlohmann::json frames);
// Whole animation, frames 1..N. With water and a non-empty waterFile, the water of every frame
// is written there (WaterFrames: water.bin of a run). A scene with more than 2000 bodies gives a
// sparse animation ("sparse": true): frames after the first list only the bodies that moved
// (docs/INTERFACES.md).
nlohmann::json simulate(const Scene&, const std::string& module = "all", const std::string& waterFile = "");

// Writes a run into dir: the exact input (scene.json) and its outcome (animation.json).
void writeRun(const Scene& initial, const nlohmann::json& animation, const std::string& dir);
// simulate() straight into the run folder dir: each frame is written to animation.json as it is
// made (and the water to water.bin), so long runs of big scenes never hold the animation in memory.
void simulateRun(const Scene&, const std::string& module, const std::string& dir);

// Saves a run into a new folder <runsDir>/<YYYY-MM-DD_HH-MM-SS>/ and returns its path.
// Never overwrites an earlier run.
std::string saveRun(const Scene& initial, const nlohmann::json& animation, const std::string& runsDir);
// Creates and returns that new, unused run folder (for runs that stream water.bin into it).
std::string newRunDir(const std::string& runsDir);
}
