#include "check.hpp"
#include "fft/agents/FlyController.hpp"

// A fly seeks a fruit 10 m away and its acceleration never exceeds fly_force / mass.
int main() {
  fft::Scene s;
  s.gravity.setZero();
  s.fly_force = .2;

  fft::Body fly;
  fly.id = "fly";
  fly.kind = "fly";
  fly.mass = .1;

  fft::Body fruit;
  fruit.id = "fruit";
  fruit.kind = "fruit";
  fruit.position = {10, 0, 0};

  s.bodies = {fly, fruit};
  fft::FlyController{}.step(s, .01);

  require(s.bodies[0].velocity.x() > 0, "Fly must seek fruit");
  require(s.bodies[0].velocity.norm() <= s.fly_force / fly.mass * .01 + 1e-9, "Thrust cap exceeded");
}
