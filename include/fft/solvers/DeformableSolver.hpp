#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Mass-spring / Projective Dynamics for deformable fruit. Not implemented yet: step() throws.
class DeformableSolver {
 public:
  void step(Scene& scene, double dt) const;
};
}
