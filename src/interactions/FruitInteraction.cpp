#include "fft/interactions/FruitInteraction.hpp"
#include "fft/model/LakeTerrain.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {
constexpr double minFruitRadius = .025;  // a fruit never shrinks below this

// The nearest fly within biting reach of the fruit (null: none; a tie: the first).
Body* flyInReach(Scene& s, const Body& fruit) {
  Body* nearest = nullptr;
  double best = 0;
  for (auto& fly : s.bodies) {
    if (fly.kind != "fly" || fly.removed) continue;
    double reach = fruit.radius + fly.radius + s.bite_distance, distance = (fruit.position - fly.position).norm();
    if (distance <= reach && (!nearest || distance < best)) nearest = &fly, best = distance;
  }
  return nearest;
}

// A fly that ate a super fruit grows to super_fly_radius (mass with the volume: constant
// density), lifted out of the ground if it now reaches into it.
void grow(const Scene& s, Body& fly) {
  if (fly.radius >= s.super_fly_radius) return;
  fly.mass *= std::pow(s.super_fly_radius / fly.radius, 3);
  fly.radius = s.super_fly_radius;
  double lowest = s.ground_z + fly.radius;
  if (s.lakeTerrain) {  // the sphere clears the triangle's plane below its centre
    Vec3 n;
    double z = LakeTerrain::surfaceAt(fly.position.x(), fly.position.y(), n);
    lowest = std::max(lowest, z + fly.radius / n.z());
  }
  fly.position.z() = std::max(fly.position.z(), lowest);
}
}  // namespace

// While a fly is close enough, the fruit shrinks at bite_rate. Mass scales with
// volume (constant density); inertia follows because Body computes it from mass and radius.
// A fruit bitten down to the minimum radius is eaten: it is removed from the simulation
// (Body::removed: no motion, no contacts, not seen by flies, not drawn).
// A super fruit (Body::super) is eaten whole by the nearest fly in reach, which grows (grow).
void FruitInteraction::step(Scene& s, double dt) const {
  for (auto& fruit : s.bodies) {
    if (fruit.kind != "fruit" || fruit.fixed || fruit.removed) continue;
    Body* fly = flyInReach(s, fruit);
    if (!fly) continue;
    if (fruit.super) {
      fruit.removed = true;
      fruit.velocity.setZero();
      fruit.angular_velocity.setZero();
      grow(s, *fly);
      continue;
    }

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
