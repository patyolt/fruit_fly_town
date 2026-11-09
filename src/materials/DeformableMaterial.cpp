#include "fft/materials/DeformableMaterial.hpp"
#include <cmath>
namespace fft { bool DeformableMaterial::valid() const { return std::isfinite(density) && std::isfinite(stiffness) && std::isfinite(damping) && density>0 && stiffness>0 && damping>=0; } }
