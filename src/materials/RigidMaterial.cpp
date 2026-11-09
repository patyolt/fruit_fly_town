#include "fft/materials/RigidMaterial.hpp"
#include <cmath>
namespace fft {
bool RigidMaterial::valid() const {
  bool densityOk = std::isfinite(density) && density > 0;
  bool frictionOk = std::isfinite(friction) && friction >= 0;
  bool restitutionOk = restitution >= 0 && restitution <= 1;
  return densityOk && frictionOk && restitutionOk;
}
}
