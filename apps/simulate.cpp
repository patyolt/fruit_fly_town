// Headless: simulate a scene and write the animation JSON.
#include "fft/io/SceneIO.hpp"
#include <iostream>
int main(int argc, char** argv) {
  if (argc < 3 || argc > 4) { std::cerr << "Usage: fft_sim scene.json animation.json [all|rigid|fly|fruit|fluid|deformable]\n"; return 2; }
  try {
    fft::simulateToFile(fft::loadScene(argv[1]), argv[2], argc == 4 ? argv[3] : "all");
    std::cout << "Saved " << argv[2] << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
