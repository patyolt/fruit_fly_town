#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Position Based Fluids for the fountain. Not implemented yet: step() throws.
class FluidSolver {
 public:
  void step(Scene& scene, double dt) const;
};
}
