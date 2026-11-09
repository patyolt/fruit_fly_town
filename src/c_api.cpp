#include "fft/c_api.h"
#include "fft/io/SceneIO.hpp"
#include <cstdio>
#include <stdexcept>
extern "C" int fft_run_module(const char* module, const char* scene, const char* animation, char* error, size_t capacity) {
  try {
    if (!module || !scene || !animation) throw std::runtime_error("Null argument");
    fft::simulateToFile(fft::loadScene(scene), animation, module);
    if (error && capacity) error[0] = 0;
    return 0;
  } catch (const std::exception& e) {
    if (error && capacity) std::snprintf(error, capacity, "%s", e.what());
    return 1;
  }
}
