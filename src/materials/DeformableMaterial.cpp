#include "fft/materials/DeformableMaterial.hpp"
#include <cmath>
namespace fft {
bool DeformableMaterial::valid() const {
  return std::isfinite(density) && density > 0 && std::isfinite(stiffness) && stiffness > 0 && std::isfinite(damping) && damping >= 0;
}
}
