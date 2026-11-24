#pragma once
namespace fft {
// Solid body (planks, fruit, flies). Friction/restitution override the body's own values.
// friction = kinetic (sliding) coefficient, static_friction = static (sticking) one,
// rolling_resistance = rolling resistance coefficient of rolling spheres (0 = none).
struct RigidMaterial {
  double density = 700, friction = .5, static_friction = .5, restitution = .2, rolling_resistance = 0;
  bool valid() const;
};
}
