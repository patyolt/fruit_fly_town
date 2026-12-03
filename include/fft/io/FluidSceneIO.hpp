#pragma once
#include "fft/model/FluidScene.hpp"
#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
namespace fft {
// Reads a fluid scene and the basin model it names (path relative to the scene file).
FluidScene loadFluidScene(const std::string& path);
// The same from JSON (e.g. the "water" section of an fft_app scene); a "basin" given as a path
// is read relative to `directory`, or it may be an inline object. `name` is for error messages.
FluidScene parseFluidScene(const nlohmann::json& j, const std::filesystem::path& directory, const std::string& name = "water");
// Writes the scene's current values in that format, with the basin inline (self-contained).
nlohmann::json fluidSceneToJson(const FluidScene& scene);
}
