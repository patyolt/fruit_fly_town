#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Steers every fly toward the nearest fruit with bounded thrust (Reynolds-style seek).
class FlyController {
 public:
  void step(Scene& scene, double dt) const;
};
}
