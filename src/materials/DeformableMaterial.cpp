#include "fft/materials/DeformableMaterial.hpp"
#include <cmath>
namespace fft {
bool DeformableMaterial::valid() const {
  auto finite = [](double v, double lowest) { return std::isfinite(v) && v >= lowest; };
  bool densityOk = finite(density, 0) && density > 0;
  bool stiffnessOk = finite(youngs_modulus, 0) && youngs_modulus > 0;
  bool poissonOk = finite(poisson_ratio, 0) && poisson_ratio < .5;
  bool dampingOk = finite(damping, 0) && finite(mass_damping, 0);
  bool plasticOk = finite(yield_strength, 0) && finite(hardening, 0);
  return densityOk && stiffnessOk && poissonOk && dampingOk && plasticOk && finite(friction, 0);
}

double DeformableMaterial::lameMu() const { return youngs_modulus / (2 * (1 + poisson_ratio)); }

double DeformableMaterial::lameLambda() const {
  return youngs_modulus * poisson_ratio / ((1 + poisson_ratio) * (1 - 2 * poisson_ratio));
}
}
