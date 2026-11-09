#include "fft/materials/RigidMaterial.hpp"
#include <cmath>
namespace fft { bool RigidMaterial::valid() const { return std::isfinite(density) && std::isfinite(friction) && std::isfinite(restitution) && density>0 && friction>=0 && restitution>=0 && restitution<=1; } }
