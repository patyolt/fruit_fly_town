#include "fft/agents/FlyController.hpp"
#include <limits>
namespace fft {
namespace {
constexpr double cruiseSpeed = 1.5;    // m/s the fly tries to reach
constexpr double responsiveness = 2;   // 1/s, how fast it corrects its velocity
constexpr double edibleRadius = .025;  // fruit this small is ignored

// Nearest fruit that is still worth biting; otherwise a point 1 m ahead in +x.
Vec3 chooseTarget(const Scene& s, const Body& fly) {
  Vec3 target = fly.position + Vec3(1, 0, 0);
  double best = std::numeric_limits<double>::infinity();
  for (const auto& fruit : s.bodies) {
    if (fruit.kind != "fruit" || !(fruit.radius > edibleRadius)) continue;
    double distance2 = (fruit.position - fly.position).squaredNorm();
    if (distance2 < best) {
      best = distance2;
      target = fruit.position;
    }
  }
  return target;
}
}  // namespace

void FlyController::step(Scene& s, double dt) const {
  for (auto& fly : s.bodies) {
    if (fly.kind != "fly" || fly.fixed) continue;

    Vec3 desiredVelocity = chooseTarget(s, fly) - fly.position;
    if (desiredVelocity.norm() > 1e-9) desiredVelocity = desiredVelocity.normalized() * cruiseSpeed;

    // Steering force, including the force needed to hover against gravity. The total is
    // capped at fly_force, so a fly can never accelerate faster than its thrust allows.
    Vec3 force = fly.mass * ((desiredVelocity - fly.velocity) * responsiveness - s.gravity);
    if (force.norm() > s.fly_force && force.norm() > 0) force *= s.fly_force / force.norm();

    fly.velocity += force / fly.mass * dt;
  }
}
}
