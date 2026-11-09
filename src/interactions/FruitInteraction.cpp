#include "fft/interactions/FruitInteraction.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
void FruitInteraction::step(Scene& s,double dt) const {
  for(auto& fruit:s.bodies) if(fruit.kind=="fruit" && !fruit.fixed && fruit.radius>.025) {
    bool biting=false;
    for(const auto& fly:s.bodies) if(fly.kind=="fly" && (fruit.position-fly.position).norm()<=fruit.radius+fly.radius+s.bite_distance) biting=true;
    if(biting) {
      double old=fruit.radius; fruit.radius=std::max(.025,old-s.bite_rate*dt);
      fruit.mass*=std::pow(fruit.radius/old,3); // Constant density; inertia is computed from current mass/radius.
    }
  }
}
}
