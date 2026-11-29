#include "check.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
#include <tuple>

namespace {
// Reference for torque-free rotation: Euler's equations in the body frame,
// I dW/dt = -W x (I W), with dq/dt = q (0, W) / 2, integrated by classic RK4 with a tiny step.
Eigen::Quaterniond tumbleReference(Eigen::Quaterniond q, fft::Vec3 W, const fft::Vec3& I, double seconds, double h) {
  auto rate = [&](const Eigen::Quaterniond& q, const fft::Vec3& W, Eigen::Vector4d& dq, fft::Vec3& dW) {
    dW = -W.cross(I.cwiseProduct(W)).cwiseQuotient(I);
    dq = .5 * (q * Eigen::Quaterniond(0, W.x(), W.y(), W.z())).coeffs();
  };
  auto shifted = [](const Eigen::Quaterniond& q, const Eigen::Vector4d& d, double t) {
    Eigen::Quaterniond r;
    r.coeffs() = q.coeffs() + t * d;
    return r;
  };
  for (int i = 0; i < int(seconds / h + .5); ++i) {
    Eigen::Vector4d a, b, c, d;
    fft::Vec3 ka, kb, kc, kd;
    rate(q, W, a, ka);
    rate(shifted(q, a, h / 2), W + h / 2 * ka, b, kb);
    rate(shifted(q, b, h / 2), W + h / 2 * kb, c, kc);
    rate(shifted(q, c, h), W + h * kc, d, kd);
    q.coeffs() += h / 6 * (a + 2 * b + 2 * c + d), W += h / 6 * (ka + 2 * kb + 2 * kc + kd);
    q.normalize();
  }
  return q;
}
fft::Vec3 angularMomentum(const fft::Body& b) {
  return b.rotation * b.localInertia().cwiseProduct(b.rotation.conjugate() * b.angular_velocity);
}
}  // namespace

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
  // It lands while the top brick is still settling, which sets it rolling (~1-2 cm/s). Without
  // rolling resistance a ball on a face that is not exactly level never stops, so ball and
  // bricks get a small one (hard ball on wood; a pair uses sqrt(a b), and boxes do not roll).
  pebble.rolling_resistance = .01;
  for (auto& b : boxes.bodies) b.rolling_resistance = .01;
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

  // 9. Torque-free tumbling: an asymmetric brick (0.4 x 0.2 x 0.1 m) spinning about a
  //    non-principal axis, no gravity, no contacts. Its world angular momentum L = I_world w must
  //    stay fixed (w itself changes: it tumbles), the rotational energy w.L/2 stay close to its
  //    start, and the orientation converge (second order) to an accurate reference as dt shrinks.
  {
    fft::Body tumbler;
    tumbler.id = "tumbler";
    tumbler.shape = "box";
    tumbler.size = {.4, .2, .1};
    tumbler.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(.3, fft::Vec3(1, 2, 3).normalized()));
    tumbler.angular_velocity = {3, 1, 6};
    const double seconds = 2;
    const Eigen::Quaterniond exact = tumbleReference(tumbler.rotation, tumbler.rotation.conjugate() * tumbler.angular_velocity,
                                                     tumbler.localInertia(), seconds, 1e-5);
    const fft::Vec3 L0 = angularMomentum(tumbler);
    const double E0 = .5 * tumbler.angular_velocity.dot(L0);
    double previous = 0;
    for (int steps : {240, 480, 960}) {
      fft::Scene air;
      air.gravity.setZero();
      air.ground_z = -100;
      air.bodies = {tumbler};
      fft::RigidBodySolver free;
      double driftL = 0, driftE = 0;
      for (int i = 0; i < int(seconds * steps); ++i) {
        free.step(air, 1. / steps);
        const fft::Body& b = air.bodies[0];
        driftL = std::max(driftL, (angularMomentum(b) - L0).norm() / L0.norm());
        driftE = std::max(driftE, std::abs(.5 * b.angular_velocity.dot(angularMomentum(b)) - E0) / E0);
      }
      const double error = air.bodies[0].rotation.angularDistance(exact);
      require(driftL < 1e-12, "Free tumbling must keep the world angular momentum");
      require(driftE < 1e-4, "Free tumbling must keep the rotational energy");
      require(error < 2e-3 && (previous == 0 || error < previous / 3), "Free tumbling must converge to the reference");
      previous = error;
    }
    require(previous < 1e-4, "Free tumbling at dt = 1/960 must be close to the reference");
  }

  // 10. Spin about a principal axis (and any spin of a sphere) is steady: w stays constant. Only
  //     the axes of the largest and smallest moments are stable; spin about the middle one (here
  //     the plank's y axis) flips over from the tiniest disturbance (tennis racket theorem), so
  //     it is not tested here.
  {
    fft::Scene air;
    air.gravity.setZero();
    air.ground_z = -100;
    fft::Body plank;
    plank.shape = "box";
    plank.size = {2, .3, .1};
    plank.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(.7, fft::Vec3(1, -1, 2).normalized()));
    for (int axis : {0, 2}) {  // smallest (long x) and largest (z) moment
      plank.id = "plank-" + std::to_string(axis);
      plank.position = {0, 3. * axis, 0};
      plank.angular_velocity = plank.rotation * (5 * fft::Vec3::Unit(axis));
      air.bodies.push_back(plank);
    }
    fft::Body sphere;
    sphere.id = "sphere";
    sphere.position = {5, 0, 0};
    sphere.angular_velocity = {1, -4, 2};
    air.bodies.push_back(sphere);
    const auto start = air.bodies;
    fft::RigidBodySolver free;
    for (int i = 0; i < 480; ++i) free.step(air, 1. / 240);
    for (int k = 0; k < 2; ++k)
      require((air.bodies[k].angular_velocity - start[k].angular_velocity).norm() < 1e-10, "Principal-axis spin must stay constant");
    require(air.bodies[2].angular_velocity == sphere.angular_velocity, "A sphere's spin must stay constant");
  }

  // 11. Tennis racket theorem: spin about the middle axis, slightly disturbed, flips over and back
  //     periodically. Exact solution (Landau & Lifshitz, Mechanics, section 37): with
  //     L^2 > 2E I2 the middle component of the body-frame angular momentum is A sn(lambda t + K),
  //     so it changes sign at t = K/lambda + n 2K/lambda, where
  //     lambda^2 = (I3 - I2)(L^2 - 2E I1) / (I1 I2 I3), k^2 = (I2 - I1)(2E I3 - L^2) / ((I3 - I2)(L^2 - 2E I1))
  //     and K = K(k) is the complete elliptic integral (here by the arithmetic-geometric mean).
  {
    fft::Body racket;
    racket.id = "racket";
    racket.shape = "box";
    racket.size = {.4, .2, .1};
    racket.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(.4, fft::Vec3(1, 1, 0).normalized()));
    const fft::Vec3 W(0, 5, .05), I = racket.localInertia();  // body frame: about the middle axis y
    racket.angular_velocity = racket.rotation * W;
    const double L2 = I.cwiseProduct(W).squaredNorm(), E2 = W.dot(I.cwiseProduct(W));
    const double lambda = std::sqrt((I[2] - I[1]) * (L2 - E2 * I[0]) / (I[0] * I[1] * I[2]));
    const double k2 = (I[1] - I[0]) * (E2 * I[2] - L2) / ((I[2] - I[1]) * (L2 - E2 * I[0]));
    double a = 1, b = std::sqrt(1 - k2);
    for (int i = 0; i < 40; ++i) std::tie(a, b) = std::make_pair((a + b) / 2, std::sqrt(a * b));
    const double K = 3.14159265358979323846 / (2 * a);
    fft::Scene air;
    air.gravity.setZero();
    air.ground_z = -100;
    air.bodies = {racket};
    fft::RigidBodySolver free;
    const fft::Vec3 L = angularMomentum(racket);
    const double dt = 1. / 240;
    double before = (racket.rotation.conjugate() * L).y();
    int flips = 0;
    for (int i = 1; i <= int(12 / dt); ++i) {
      free.step(air, dt);
      double now = (air.bodies[0].rotation.conjugate() * L).y();
      if ((now > 0) != (before > 0)) {
        double t = i * dt - dt * now / (now - before);  // sign change, linearly interpolated
        require(near(t, (K + 2 * K * flips) / lambda, 1e-3), "Middle-axis flip must come at the exact time");
        ++flips;
      }
      before = now;
    }
    require(flips == 3, "Middle-axis spin must flip over three times in 12 s");
  }

  // 12. Edge landings (two-point joint solve, docs/RIGID_BODY.md 4.7). A plank (1 x 0.3 x 0.15 m,
  //     mu 0.5, e 0.5, 10 passes) tilted 0.4 rad about y lands on its short edge: two corners.
  //     Tilted by beta about x as well, one corner is delta lower and touches first.
  //     a) delta = 0: by symmetry the plank must stay in the x-z plane. Solving the corners one
  //        after the other left a remainder that drifted it sideways (3.9 mm in 1 s); now < 1e-5 m.
  //     b) Corners in the same step act simultaneously: 10 passes give what 100 give.
  //     c) delta = 1 cm: the corners land in different steps; the real roll this causes matches
  //        a reference with a 64x smaller step and 100 passes.
  //     d) A thick plank (random-04 of plank_drops) lands on two edges at once: four points, a
  //        group passed over until it agrees. It must stay in its plane too (was 51 mm in 3 s).
  {
    struct Landing {
      fft::Vec3 v, w;
      double sideways;  // largest |y| of the centre (m)
    };
    auto land = [](double delta, int substeps, int passes, double seconds) {
      fft::Body plank;
      plank.id = "plank";
      plank.shape = "box";
      plank.size = {1, .3, .15};
      plank.mass = 31.5;
      plank.restitution = .5, plank.friction = .5, plank.static_friction = .5;
      plank.rotation = Eigen::AngleAxisd(std::asin(delta / .3), fft::Vec3::UnitX()) * Eigen::AngleAxisd(.4, fft::Vec3::UnitY());
      double low = 1e9;
      for (int i = 0; i < 8; ++i)
        low = std::min(low, (plank.rotation * fft::Vec3(i & 1 ? .5 : -.5, i & 2 ? .15 : -.15, i & 4 ? .075 : -.075)).z());
      plank.position = {0, 0, .3 - low};  // lowest corner 0.3 m above the ground
      fft::Scene scene;
      scene.solver_iterations = passes;
      scene.bodies = {plank};
      fft::RigidBodySolver edge;
      const double dt = 1. / 240 / substeps;
      Landing out{{}, {}, 0};
      for (int i = 0; i < int(std::lround(seconds / dt)); ++i) {
        edge.step(scene, dt);
        out.sideways = std::max(out.sideways, std::abs(scene.bodies[0].position.y()));
      }
      out.v = scene.bodies[0].velocity, out.w = scene.bodies[0].angular_velocity;
      return out;
    };
    // Velocity difference at the plank's corners (half width 0.5 m): out of plane, in plane.
    auto outOfPlane = [](const Landing& a, const Landing& b) {
      return fft::Vec3(a.v.y() - b.v.y(), .5 * (a.w.x() - b.w.x()), .5 * (a.w.z() - b.w.z())).norm();
    };
    auto inPlane = [](const Landing& a, const Landing& b) {
      return fft::Vec3(a.v.x() - b.v.x(), a.v.z() - b.v.z(), .5 * (a.w.y() - b.w.y())).norm();
    };

    Landing level = land(0, 1, 10, 1);
    require(level.sideways < 1e-5, "A level edge landing must not drift sideways");
    require(std::abs(level.w.x()) < 1e-3 && std::abs(level.w.z()) < 1e-3, "A level edge landing must not spin out of plane");

    Landing same10 = land(5e-4, 1, 10, .3), same100 = land(5e-4, 1, 100, .3);
    require(outOfPlane(same10, same100) < 1e-3 && inPlane(same10, same100) < 1e-3,
            "Two corners in one step: 10 passes must give the converged answer");

    Landing first = land(.01, 1, 10, .3), reference = land(.01, 64, 100, .3);
    require(std::abs(reference.w.x()) > 3, "A corner landing first must make the plank roll");
    require(outOfPlane(first, reference) < .05 && inPlane(first, reference) < .02 * reference.v.norm(),
            "A corner landing first must match the fine-step reference");

    fft::Body thick;
    thick.id = "thick";
    thick.shape = "box";
    thick.size = {.989, .258, .269};
    thick.mass = 48.047;
    thick.restitution = .554, thick.friction = .346, thick.static_friction = .392;
    thick.position = {0, 0, 1.262270338};
    thick.rotation = Eigen::Quaterniond(.4123095512106547, 0, .9110438156205598, 0);
    thick.velocity = {1.921, 0, -1.528};
    thick.angular_velocity = {0, -2.545, 0};
    fft::Scene drop;
    drop.solver_iterations = 10;
    drop.bodies = {thick};
    fft::RigidBodySolver thickSolver;
    double sideways = 0;
    for (int i = 0; i < 3 * 240; ++i) {
      thickSolver.step(drop, 1. / 240);
      sideways = std::max(sideways, std::abs(drop.bodies[0].position.y()));
    }
    require(sideways < 1e-3, "A plank landing on two edges at once must not drift sideways");
  }
}
