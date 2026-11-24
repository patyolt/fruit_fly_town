#include "check.hpp"
#include "fft/solvers/RigidBodySolver.hpp"

int main() {
  // One solver per scene: a solver remembers last step's contacts (warm starting).
  fft::RigidBodySolver solver;

  // 1. A dropped ball comes to rest on the ground without sinking or floating. The solver leaves
  //    an overlap of 0.1 mm (kSlop in RigidBodySolver.cpp) so the resting contact persists.
  fft::Scene s;
  fft::Body ball;
  ball.id = "ball";
  ball.position = {0, 0, 2};
  ball.radius = .5;
  ball.restitution = 0;
  s.bodies.push_back(ball);
  for (int i = 0; i < 1200; ++i) solver.step(s, 1. / 240);
  require(near(s.bodies[0].position.z(), .5 - 1e-4, 1e-5), "Ground penetration or floating");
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

  // 4. Boxes: a brick dropped tilted lands and rests flat on the ground, a second brick
  //    dropped on it rests on top, a ball dropped on that rests on the top face.
  fft::Scene boxes;
  boxes.solver_iterations = 10;
  fft::Body brick;
  brick.id = "bottom";
  brick.shape = "box";
  brick.size = {.4, .4, .2};
  brick.mass = 11;
  brick.restitution = .1;
  brick.position = {0, 0, .5};
  brick.rotation = Eigen::AngleAxisd(.3, fft::Vec3(1, 1, 0).normalized());
  boxes.bodies.push_back(brick);
  brick.id = "top";
  brick.position = {.05, 0, 1.2};
  brick.rotation.setIdentity();
  boxes.bodies.push_back(brick);
  fft::Body pebble;
  pebble.id = "ball";
  pebble.radius = .1;
  pebble.position = {0, .05, 1.8};
  pebble.restitution = 0;
  boxes.bodies.push_back(pebble);
  fft::RigidBodySolver boxSolver;
  for (int i = 0; i < 3 * 240; ++i) boxSolver.step(boxes, 1. / 240);
  auto upright = [](const fft::Body& b) { return std::abs((b.rotation * fft::Vec3::UnitZ()).z()) > .999; };
  require(near(boxes.bodies[0].position.z(), .1, 2e-3) && upright(boxes.bodies[0]), "Brick must rest flat on the ground");
  require(near(boxes.bodies[1].position.z(), .3, 2e-3) && upright(boxes.bodies[1]), "Brick must rest on the brick");
  require(near(boxes.bodies[2].position.z(), .5, 2e-3), "Ball must rest on the top brick");
  for (const auto& b : boxes.bodies) require(b.velocity.norm() < .02, "Resting bodies must be nearly still");

  // 5. Coulomb sliding: a brick pushed at v0 = 3 m/s on flat ground decelerates at mu_k * g
  //    and stops after d = v0^2 / (2 mu_k g) = 1.147 m (it starts touching: z = 0.1 - slop).
  const double g = 9.81;
  fft::Scene flat;
  brick.id = "slider";
  brick.position = {0, 0, .1 - 1e-4};
  brick.velocity = {3, 0, 0};
  brick.restitution = 0;
  brick.friction = .4;
  brick.static_friction = .6;
  flat.bodies.push_back(brick);
  fft::RigidBodySolver flatSolver;
  for (int i = 0; i < 2 * 240; ++i) flatSolver.step(flat, 1. / 240);
  double stop = 3 * 3 / (2 * .4 * g);
  require(near(flat.bodies[0].position.x(), stop, .01 * stop), "Sliding brick must stop after v0^2/(2 mu_k g)");
  require(flat.bodies[0].velocity.norm() < 1e-3, "Brick must stay stopped (static friction)");

  // 5b. Same brick on an icy ground material: mu_k = sqrt(0.4 * 0.1) = 0.2 doubles the distance.
  fft::Scene icy;
  fft::RigidMaterial ice;
  ice.friction = .1;
  ice.static_friction = .1;
  icy.materials["ice"] = ice;
  icy.ground_material = "ice";
  icy.bodies.push_back(brick);
  fft::RigidBodySolver icySolver;
  for (int i = 0; i < 3 * 240; ++i) icySolver.step(icy, 1. / 240);
  double icyStop = 3 * 3 / (2 * std::sqrt(.4 * .1) * g) - 3. / 240 / 2;  // minus the Euler offset v0 dt / 2
  require(near(icy.bodies[0].position.x(), icyStop, .005 * icyStop), "Ground material must set the ground's friction");

  // 6. Static vs kinetic friction on a 25 degree incline (gravity tilted by 25 degrees, so the
  //    ground acts as the slope; +x is downhill). tan 25 = 0.466:
  //    a) mu_s = 0.6 > 0.466: stays put.
  //    b) mu_s = 0.4 < 0.466: breaks loose and slides with a = g (sin - mu_k cos), mu_k = 0.3.
  //    c) mu_s = 0.6 but already sliding at 1 m/s with mu_k = 0.4 < 0.466: keeps accelerating
  //       with a = g (sin - mu_k cos) although static friction could have held it at rest.
  const double angle = 25 * M_PI / 180, T = 2;
  fft::Scene incline;
  incline.gravity = g * fft::Vec3(std::sin(angle), 0, -std::cos(angle));
  brick.velocity.setZero();
  brick.id = "holds";
  incline.bodies.push_back(brick);
  brick.id = "breaks";
  brick.position.y() = 1;
  brick.friction = .3;
  brick.static_friction = .4;
  incline.bodies.push_back(brick);
  brick.id = "keeps-sliding";
  brick.position.y() = 2;
  brick.velocity.x() = 1;
  brick.friction = .4;
  brick.static_friction = .6;
  incline.bodies.push_back(brick);
  fft::RigidBodySolver inclineSolver;
  for (int i = 0; i < T * 240; ++i) inclineSolver.step(incline, 1. / 240);
  auto slideDistance = [&](double v0, double mu) {
    return v0 * T + .5 * g * (std::sin(angle) - mu * std::cos(angle)) * T * T;
  };
  require(std::abs(incline.bodies[0].position.x()) < 1e-3, "Static friction must hold the brick on the incline");
  require(near(incline.bodies[1].position.x(), slideDistance(0, .3), .02 * slideDistance(0, .3)),
          "Brick beyond static friction must slide with kinetic friction");
  require(near(incline.bodies[2].position.x(), slideDistance(1, .4), .01 * slideDistance(1, .4)),
          "Sliding brick must keep kinetic friction");

  // 7. Rolling resistance: a ball rolling without slipping at v0 = 2 m/s. With c_rr = 0 it keeps
  //    rolling; with c_rr = 0.1 the torque c_rr N R decelerates it at a = 5/7 c_rr g (solid
  //    sphere, I = 2/5 m R^2), so it stops after v0^2 / (2a) = 2.854 m (minus Euler's v0 dt / 2).
  fft::Scene rolling;
  fft::Body roller;
  roller.id = "free";
  roller.radius = .1;
  roller.restitution = 0;
  roller.position = {0, 0, .1 - 1e-4};
  roller.velocity = {2, 0, 0};
  roller.angular_velocity = {0, 2 / .1, 0};  // rolling: v = w R
  rolling.bodies.push_back(roller);
  roller.id = "resisted";
  roller.position.y() = 1;
  roller.rolling_resistance = .1;
  rolling.bodies.push_back(roller);
  fft::RigidBodySolver rollingSolver;
  for (int i = 0; i < 5 * 240; ++i) rollingSolver.step(rolling, 1. / 240);
  require(near(rolling.bodies[0].velocity.x(), 2, 1e-9), "Without rolling resistance a ball rolls on");
  double rollStop = 2 * 2 / (2 * 5. / 7 * .1 * g) - 2. / 240 / 2;
  require(near(rolling.bodies[1].position.x(), rollStop, .005 * rollStop), "Rolling resistance must stop the ball after 7 v0^2 / (10 c g)");
  require(rolling.bodies[1].velocity.norm() < 1e-3 && rolling.bodies[1].angular_velocity.norm() < 1e-2, "Stopped ball must stay");

  // 8. Sleeping: a stack of three bricks at rest falls asleep as one island and does not move;
  //    a ball thrown at the top brick wakes the whole island; a velocity set from outside
  //    (e.g. a fly's thrust) wakes a sleeping body.
  fft::Scene sleepy;
  sleepy.sleeping = true;
  brick.velocity.setZero();
  for (int k = 0; k < 3; ++k) {
    brick.id = "brick-" + std::to_string(k);
    brick.position = {0, 0, .1 + .2 * k - 1e-4 * (k + 1)};
    sleepy.bodies.push_back(brick);
  }
  fft::Body thrown;
  thrown.id = "thrown";
  thrown.radius = .1;
  thrown.mass = 5;
  thrown.position = {-3, 0, 3};  // far away, launched later
  thrown.fixed = true;
  sleepy.bodies.push_back(thrown);
  fft::Body loner = brick;
  loner.id = "loner";
  loner.position = {3, 3, .1 - 1e-4};
  sleepy.bodies.push_back(loner);
  fft::RigidBodySolver sleepSolver;
  for (int i = 0; i < 240; ++i) sleepSolver.step(sleepy, 1. / 240);
  for (int k = 0; k < 3; ++k) require(sleepSolver.isAsleep("brick-" + std::to_string(k)), "Resting stack must fall asleep");
  fft::Vec3 topBefore = sleepy.bodies[2].position;
  for (int i = 0; i < 240; ++i) sleepSolver.step(sleepy, 1. / 240);
  require(sleepy.bodies[2].position == topBefore, "A sleeping body must not move");
  sleepy.bodies[4].velocity = {0, 0, 1};  // pushed from outside
  sleepSolver.step(sleepy, 1. / 240);
  require(!sleepSolver.isAsleep("loner") && sleepSolver.isAsleep("brick-0"), "Outside push wakes only that body");
  sleepy.bodies[3].fixed = false;  // throw the ball at the top brick: v = 8 m/s, lands at t = 0.375 s
  sleepy.bodies[3].position = {-3, 0, .5 + .5 * g * .375 * .375};
  sleepy.bodies[3].velocity = {8, 0, 0};
  for (int i = 0; i < 120; ++i) sleepSolver.step(sleepy, 1. / 240);
  for (int k = 0; k < 3; ++k) require(!sleepSolver.isAsleep("brick-" + std::to_string(k)), "A hit wakes the whole island");
  require(sleepy.bodies[2].position.x() > topBefore.x() + .05, "The hit brick must move");
}
