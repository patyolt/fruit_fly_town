// Headless: simulate a scene and save it as a new run folder runs/<date_time>/.
#include "fft/io/SceneIO.hpp"
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2 || argc > 3) {
    std::cerr << "Usage: fft_sim scene.json [all|rigid|fly|fruit|fluid|deformable]\n";
    return 2;
  }
  try {
    fft::Scene scene = fft::loadScene(argv[1]);
    std::string module = argc == 3 ? argv[2] : "all";
    std::string dir = fft::saveRun(scene, fft::simulate(scene, module), FFT_SOURCE_DIR "/runs");
    std::cout << "Saved run to " << dir << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
