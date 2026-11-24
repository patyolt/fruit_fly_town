#include "fft/materials/RigidMaterial.hpp"
#include <cmath>
namespace fft {
bool RigidMaterial::valid() const {
  bool densityOk = std::isfinite(density) && density > 0;
  bool frictionOk = std::isfinite(static_friction) && friction >= 0 && static_friction >= friction;
  bool restitutionOk = restitution >= 0 && restitution <= 1;
  bool rollingOk = std::isfinite(rolling_resistance) && rolling_resistance >= 0;
  return densityOk && frictionOk && restitutionOk && rollingOk;
}
}
