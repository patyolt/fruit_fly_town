#include "check.hpp"
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/RigidMaterial.hpp"
#include <limits>
int main() {
  fft::RigidMaterial r; fft::FluidMaterial f; fft::DeformableMaterial d;
  require(r.valid() && f.valid() && d.valid(), "Default materials must be valid");
  r.density = -1; f.smoothing_radius = 0; d.youngs_modulus = -1;
  require(!r.valid() && !f.valid() && !d.valid(), "Nonphysical materials accepted");
  r.density = std::numeric_limits<double>::infinity();
  require(!r.valid(), "Infinite density accepted");
  fft::DeformableMaterial incompressible;
  incompressible.poisson_ratio = .5;
  require(!incompressible.valid(), "Poisson ratio 0.5 (incompressible) accepted");
  fft::DeformableMaterial steel;
  steel.youngs_modulus = 200e9;
  steel.poisson_ratio = .3;
  require(near(steel.lameMu(), 76.923e9, 1e6) && near(steel.lameLambda(), 115.385e9, 1e6), "Lame parameters");
}
