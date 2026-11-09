#pragma once
namespace fft {
// Position Based Fluids parameters (fountain).
struct FluidMaterial {
  double rest_density = 1000, viscosity = .01, smoothing_radius = .1;
  int iterations = 4;
  bool valid() const;
};
}
