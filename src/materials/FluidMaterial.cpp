#include "fft/materials/FluidMaterial.hpp"
#include <cmath>
namespace fft {
bool FluidMaterial::valid() const {
  return std::isfinite(rest_density) && rest_density > 0 && std::isfinite(viscosity) && viscosity >= 0 &&
         std::isfinite(smoothing_radius) && smoothing_radius > 0 && iterations > 0;
}
}
