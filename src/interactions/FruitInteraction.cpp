#include "fft/interactions/FruitInteraction.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {
constexpr double minFruitRadius = .025;  // a fruit never shrinks below this

bool flyInReach(const Scene& s, const Body& fruit) {
  for (const auto& fly : s.bodies) {
    if (fly.kind != "fly" || fly.removed) continue;
    double reach = fruit.radius + fly.radius + s.bite_distance;
    if ((fruit.position - fly.position).norm() <= reach) return true;
  }
  return false;
}
}  // namespace

// While a fly is close enough, the fruit shrinks at bite_rate. Mass scales with
// volume (constant density); inertia follows because Body computes it from mass and radius.
// A fruit bitten down to the minimum radius is eaten: it is removed from the simulation
// (Body::removed: no motion, no contacts, not seen by flies, not drawn).
void FruitInteraction::step(Scene& s, double dt) const {
  for (auto& fruit : s.bodies) {
    if (fruit.kind != "fruit" || fruit.fixed || fruit.removed) continue;
    if (!flyInReach(s, fruit)) continue;

    double oldRadius = fruit.radius;
    fruit.radius = std::max(minFruitRadius, oldRadius - s.bite_rate * dt);
    fruit.mass *= std::pow(fruit.radius / oldRadius, 3);
    if (fruit.radius <= minFruitRadius) {
      fruit.removed = true;
      fruit.velocity.setZero();
      fruit.angular_velocity.setZero();
    }
  }
}
}
