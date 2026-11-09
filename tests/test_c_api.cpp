#include "check.hpp"
#include "fft/c_api.h"
#include <cstring>
int main() {
  char error[128];
  require(fft_run_module(nullptr, nullptr, nullptr, error, sizeof error) != 0, "Null arguments accepted");
  require(std::strlen(error) > 0, "Error message missing");
  char tiny[1] = {'x'};
  fft_run_module(nullptr, nullptr, nullptr, tiny, 1);
  require(tiny[0] == 0, "Error buffer not terminated");
}
