#include "check.hpp"
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/RigidMaterial.hpp"
#include <limits>
int main() {
  fft::RigidMaterial r; fft::FluidMaterial f; fft::DeformableMaterial d;
  require(r.valid() && f.valid() && d.valid(), "Default materials must be valid");
  r.density = -1; f.smoothing_radius = 0; d.stiffness = -1;
  require(!r.valid() && !f.valid() && !d.valid(), "Nonphysical materials accepted");
  r.density = std::numeric_limits<double>::infinity();
  require(!r.valid(), "Infinite density accepted");
}
