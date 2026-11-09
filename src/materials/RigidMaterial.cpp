#include "fft/materials/RigidMaterial.hpp"
#include <cmath>
namespace fft {
bool RigidMaterial::valid() const {
  return std::isfinite(density) && density > 0 && std::isfinite(friction) && friction >= 0 && restitution >= 0 && restitution <= 1;
}
}
