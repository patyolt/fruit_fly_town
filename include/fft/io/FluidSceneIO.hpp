#pragma once
#include "fft/model/FluidScene.hpp"
#include <string>
namespace fft {
// Reads a fluid scene and the basin model it names (path relative to the scene file).
FluidScene loadFluidScene(const std::string& path);
}
