#pragma once
#include "fft/model/Body.hpp"
#include <string>
#include <vector>
#include <map>
#include <variant>
#include "fft/materials/RigidMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/DeformableMaterial.hpp"
namespace fft {
struct Scene {
  int schema_version=1, fps=30, frames=120, solver_iterations=8;
  double timestep=1.0/120, ground_z=0, fly_force=2, bite_rate=.06, bite_distance=.15;
  Vec3 gravity{0,0,-9.81};
  bool enable_fly=true, enable_biting=true, enable_fluid=false, enable_deformable=false;
  std::map<std::string,std::variant<RigidMaterial,FluidMaterial,DeformableMaterial>> materials;
  std::vector<Body> bodies;
  void validate() const;
};
}
