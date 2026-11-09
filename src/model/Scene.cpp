#include "fft/model/Scene.hpp"
#include <stdexcept>
#include <set>
#include <cmath>
namespace fft {
void Scene::validate() const {
  if(schema_version!=1 || fps<1 || fps>240 || frames<1 || frames>100000 || !std::isfinite(timestep) || timestep<1e-6 || timestep>.1 || !gravity.allFinite() || !std::isfinite(ground_z)) throw std::runtime_error("Invalid scene version, timing, or gravity");
  if(solver_iterations<1 || solver_iterations>100 || !std::isfinite(fly_force) || fly_force<0 || !std::isfinite(bite_rate) || bite_rate<0 || !std::isfinite(bite_distance) || bite_distance<0) throw std::runtime_error("Invalid solver or interaction parameters");
  for(const auto& [name,material]:materials) if(!std::visit([](const auto& m){return m.valid();},material)) throw std::runtime_error("Invalid material: "+name);
  std::set<std::string> ids;
  for(const auto& b:bodies) {
    if(!b.material.empty() && !materials.contains(b.material)) throw std::runtime_error("Unknown material: "+b.material);
    if(b.id.empty() || !ids.insert(b.id).second) throw std::runtime_error("Body IDs must be nonempty and unique");
    if(b.shape!="sphere" && b.shape!="box") throw std::runtime_error("Supported collision shapes: sphere, box");
    if(b.kind!="rigid" && b.kind!="fruit" && b.kind!="fly") throw std::runtime_error("Unsupported body kind: "+b.kind);
    if(!b.position.allFinite() || !b.velocity.allFinite() || !b.angular_velocity.allFinite() || !b.rotation.coeffs().allFinite() || b.rotation.norm()<1e-8 || !b.size.allFinite() || b.size.minCoeff()<=0 || !std::isfinite(b.mass) || b.mass<=0 || !std::isfinite(b.radius) || b.radius<=0 || !std::isfinite(b.friction) || b.friction<0 || !std::isfinite(b.restitution) || b.restitution<0 || b.restitution>1) throw std::runtime_error("Invalid physical properties for "+b.id);
  }
}
}
