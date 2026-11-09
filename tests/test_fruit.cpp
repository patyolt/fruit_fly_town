#include "check.hpp"
#include "fft/interactions/FruitInteraction.hpp"

int main() {
  fft::Scene s;
  fft::Body fruit;
  fruit.id = "fruit";
  fruit.kind = "fruit";
  fruit.radius = .3;
  fruit.mass = 2;

  fft::Body fly;
  fly.id = "fly";
  fly.kind = "fly";
  fly.position = {.35, 0, 0};  // within biting reach
  s.bodies = {fruit, fly};

  // 1. A nearby fly shrinks the fruit; mass follows volume so density stays constant.
  fft::FruitInteraction{}.step(s, .1);
  require(s.bodies[0].radius < .3, "Bite did not shrink fruit");
  require(near(s.bodies[0].mass, 2 * std::pow(s.bodies[0].radius / .3, 3)), "Density changed when biting");
  require(s.bodies[0].inverseInertia().allFinite(), "Invalid fruit inertia");

  // 2. A distant fly does not bite.
  s.bodies[1].position = {100, 0, 0};
  double radius = s.bodies[0].radius;
  fft::FruitInteraction{}.step(s, 1);
  require(near(radius, s.bodies[0].radius), "Distant fly must not bite");
}
