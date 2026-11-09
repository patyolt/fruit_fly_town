#include "fft/agents/FlyController.hpp"
#include <limits>
namespace fft {
void FlyController::step(Scene& s,double dt) const {
  for(auto& fly:s.bodies) if(fly.kind=="fly" && !fly.fixed) {
    Vec3 target=fly.position+Vec3(1,0,0); double best=std::numeric_limits<double>::infinity();
    for(const auto& fruit:s.bodies) if(fruit.kind=="fruit" && fruit.radius>.025) {
      double d=(fruit.position-fly.position).squaredNorm(); if(d<best) { best=d; target=fruit.position; }
    }
    Vec3 desired=target-fly.position;
    if(desired.norm()>1e-9) desired=desired.normalized()*1.5;
    // Gravity compensation is part of the thrust budget, so acceleration remains bounded.
    Vec3 force=fly.mass*((desired-fly.velocity)*2-s.gravity);
    if(force.norm()>s.fly_force && force.norm()>0) force*=s.fly_force/force.norm();
    fly.velocity+=force/fly.mass*dt;
  }
}
}
