#pragma once
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/RigidMaterial.hpp"
#include "fft/model/Body.hpp"
#include <map>
#include <variant>
#include <vector>
namespace fft {
using Material = std::variant<RigidMaterial, FluidMaterial, DeformableMaterial>;
struct Scene {
  int fps = 30, frames = 120, solver_iterations = 8;
  double timestep = 1.0 / 120, ground_z = 0, fly_force = 2, bite_rate = .06, bite_distance = .15;
  Vec3 gravity{0, 0, -9.81};
  bool enable_fly = true, enable_biting = true;
  std::map<std::string, Material> materials;
  std::vector<Body> bodies;
  void validate() const;  // throws std::runtime_error
  template <class M> bool uses() const {  // does any body use a material of type M?
    for (const auto& b : bodies)
      if (auto it = materials.find(b.material); it != materials.end() && std::holds_alternative<M>(it->second)) return true;
    return false;
  }
};
}
