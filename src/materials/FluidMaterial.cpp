#include "fft/materials/FluidMaterial.hpp"
#include <cmath>
namespace fft { bool FluidMaterial::valid() const { return std::isfinite(rest_density) && std::isfinite(viscosity) && std::isfinite(smoothing_radius) && rest_density>0 && viscosity>=0 && smoothing_radius>0 && iterations>0; } }
