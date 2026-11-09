#include "fft/materials/DeformableMaterial.hpp"
#include <cmath>
namespace fft {
bool DeformableMaterial::valid() const {
  bool densityOk = std::isfinite(density) && density > 0;
  bool stiffnessOk = std::isfinite(stiffness) && stiffness > 0;
  bool dampingOk = std::isfinite(damping) && damping >= 0;
  return densityOk && stiffnessOk && dampingOk;
}
}
