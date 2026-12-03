// Headless: simulate a scene and save it as a new run folder runs/<date_time>/
// (scene.json, animation.json, and water.bin if the scene has water).
#include "fft/io/SceneIO.hpp"
#include <filesystem>
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2 || argc > 3) {
    std::cerr << "Usage: fft_sim scene.json [all|rigid|fly|fruit|fluid|deformable]\n";
    return 2;
  }
  try {
    fft::Scene scene = fft::loadScene(argv[1]);
    std::string module = argc == 3 ? argv[2] : "all";
    std::string dir = fft::newRunDir(FFT_SOURCE_DIR "/runs");
    std::string water = (std::filesystem::path(dir) / "water.bin").string();
    nlohmann::json animation = fft::simulate(scene, module, water);
    fft::writeRun(scene, animation, dir);
    std::cout << "Saved run to " << dir << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
