#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Fruit shrinks (and loses mass) while a fly is within biting reach.
class FruitInteraction {
 public:
  void step(Scene& scene, double dt) const;
};
}
