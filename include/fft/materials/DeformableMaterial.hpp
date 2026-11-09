#pragma once
namespace fft {
// Mass-spring / Projective Dynamics parameters (deformable fruit).
struct DeformableMaterial {
  double density = 1000, stiffness = 1000, damping = .1;
  bool valid() const;
};
}
