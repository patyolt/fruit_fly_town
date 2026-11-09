#include "fft/materials/FluidMaterial.hpp"
#include <cmath>
namespace fft {
bool FluidMaterial::valid() const {
  bool densityOk = std::isfinite(rest_density) && rest_density > 0;
  bool viscosityOk = std::isfinite(viscosity) && viscosity >= 0;
  bool kernelOk = std::isfinite(smoothing_radius) && smoothing_radius > 0;
  return densityOk && viscosityOk && kernelOk && iterations > 0;
}
}
