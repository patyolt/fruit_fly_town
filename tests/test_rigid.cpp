#include "check.hpp"
#include "fft/solvers/RigidBodySolver.hpp"

int main() {
  fft::RigidBodySolver solver;

  // 1. A dropped ball comes to rest on the ground without sinking or floating.
  fft::Scene s;
  fft::Body ball;
  ball.id = "ball";
  ball.position = {0, 0, 2};
  ball.radius = .5;
  ball.restitution = 0;
  s.bodies.push_back(ball);
  for (int i = 0; i < 1200; ++i) solver.step(s, 1. / 240);
  require(near(s.bodies[0].position.z(), .5, 1e-5), "Ground penetration or floating");
  require(s.bodies[0].velocity.norm() < .05, "Resting sphere must settle");

  // 2. Restitution 0.5: hitting the ground at 2 m/s bounces back at 1 m/s.
  s.gravity.setZero();
  s.bodies[0].position.z() = .49;
  s.bodies[0].velocity.z() = -2;
  s.bodies[0].restitution = .5;
  solver.step(s, .001);
  require(near(s.bodies[0].velocity.z(), 1), "Restitution failed");

  // 3. Head-on elastic collision of equal spheres swaps their velocities.
  s.ground_z = -100;
  s.bodies[0].position = {-.49, 0, 0};
  s.bodies[0].velocity = {1, 0, 0};
  s.bodies[0].restitution = 1;
  fft::Body second = s.bodies[0];
  second.id = "second";
  second.position = {.49, 0, 0};
  second.velocity = {-1, 0, 0};
  s.bodies.push_back(second);
  solver.step(s, .001);
  require(near(s.bodies[0].velocity.x(), -1) && near(s.bodies[1].velocity.x(), 1), "Elastic equal-mass collision failed");
  fft::Vec3 momentum = s.bodies[0].mass * s.bodies[0].velocity + s.bodies[1].mass * s.bodies[1].velocity;
  require(momentum.norm() < 1e-8, "Momentum not conserved");
}
