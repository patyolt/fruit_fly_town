#pragma once
namespace fft {
// Solid body (planks, fruit, flies). Friction/restitution override the body's own values.
struct RigidMaterial {
  double density = 700, friction = .5, restitution = .2;
  bool valid() const;
};
}
