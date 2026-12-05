// Headless, for rendering only: reconstructs the water surface of every frame of an fft_sim run
// (RUN_DIR/water.bin) and writes RUN_DIR/surface.bin, which scripts/blender_import.py then
// loads instead of rebuilding the surface in Blender on each frame. The physics is untouched.
#include "fft/io/FluidRun.hpp"
#include "fft/io/WaterFrames.hpp"
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: fft_surface RUN_DIR   (a run of fft_sim with water.bin)\n";
    return 2;
  }
  try {
    std::filesystem::path dir(argv[1]);
    std::ifstream sceneFile(dir / "scene.json");
    if (!sceneFile) throw std::runtime_error("Cannot read " + (dir / "scene.json").string());
    // Particle spacing as the importer uses it: half the smoothing radius.
    double spacing = nlohmann::json::parse(sceneFile).at("water").at("material").at("smoothing_radius").get<double>() / 2;
    fft::WaterFrameReader water((dir / "water.bin").string());
    int frames = int(water.frames());
    double seconds = fft::writeSurfaceFile(
        (dir / "surface.bin").string(), frames, [&](int k) { return water.read(size_t(k)).xyz; }, spacing, 1,
        [](int done, int total) { std::printf("\rsurface %d/%d", done, total), std::fflush(stdout); });
    std::printf("\nWrote %s (%d frames, %.0f s)\n", (dir / "surface.bin").c_str(), frames, seconds);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
