#pragma once
#include "fft/model/Scene.hpp"
namespace fft {
// Fruit shrinks (and loses mass) while a fly is within biting reach; a super fruit is eaten
// whole and its eater grows to Scene::super_fly_radius.
class FruitInteraction {
 public:
  void step(Scene& scene, double dt) const;
};
}
