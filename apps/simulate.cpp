// Headless: simulate a scene and save it as a new run folder runs/<date_time>/
// (scene.json, animation.json, and water.bin if the scene has water), or FFT_RUNS_DIR/<date_time>/.
#include "fft/io/SceneIO.hpp"
#include <cstdlib>
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2 || argc > 3) {
    std::cerr << "Usage: fft_sim scene.json [all|rigid|fly|fruit|fluid|deformable]\n";
    return 2;
  }
  try {
    fft::Scene scene = fft::loadScene(argv[1]);
    std::string module = argc == 3 ? argv[2] : "all";
    // FFT_RUNS_DIR puts the run folder elsewhere (e.g. a larger disk) instead of runs/.
    const char* runs = std::getenv("FFT_RUNS_DIR");
    std::string dir = fft::newRunDir(runs && *runs ? runs : FFT_SOURCE_DIR "/runs");
    fft::simulateRun(scene, module, dir);
    std::cout << "Saved run to " << dir << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
