#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Gravity, integration, ground contact and sphere-sphere impulses (Catto-style).
class RigidBodySolver {
 public:
  void step(Scene& scene, double dt) const;
};
}
