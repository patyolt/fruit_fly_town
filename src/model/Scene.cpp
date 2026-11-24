#include "fft/model/Scene.hpp"
#include <cmath>
#include <set>
#include <stdexcept>
namespace fft {
namespace {
void require(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}
bool finite(double x) { return std::isfinite(x); }
bool nonNegative(double x) { return finite(x) && x >= 0; }
bool positive(double x) { return finite(x) && x > 0; }

void validateBody(const Body& b, const Scene& s) {
  const std::string& id = b.id;
  require(b.material.empty() || s.materials.contains(b.material), id + ": unknown material " + b.material);
  require(b.shape == "sphere" || b.shape == "box", id + ": shape must be sphere or box");
  require(b.kind == "rigid" || b.kind == "fruit" || b.kind == "fly", id + ": kind must be rigid, fruit or fly");

  bool poseOk = b.position.allFinite() && b.rotation.coeffs().allFinite() && b.rotation.norm() > 1e-8;
  bool velocityOk = b.velocity.allFinite() && b.angular_velocity.allFinite();
  require(poseOk && velocityOk, id + ": invalid pose or velocity");

  require(b.size.allFinite() && b.size.minCoeff() > 0 && positive(b.radius), id + ": size and radius must be positive");
  require(positive(b.mass), id + ": mass must be positive");
  require(nonNegative(b.friction), id + ": friction must be >= 0");
  require(finite(b.static_friction) && b.static_friction >= b.friction, id + ": static_friction must be >= friction");
  require(b.restitution >= 0 && b.restitution <= 1, id + ": restitution must be in [0, 1]");
  require(nonNegative(b.rolling_resistance), id + ": rolling_resistance must be >= 0");
}
}  // namespace

void Scene::validate() const {
  require(fps >= 1 && fps <= 240 && frames >= 1, "Invalid fps or frame count");
  require(finite(timestep) && timestep >= 1e-6 && timestep <= .1, "Timestep must be in [1e-6, 0.1]");
  require(gravity.allFinite() && finite(ground_z), "Invalid gravity or ground height");
  require(solver_iterations >= 1 && solver_iterations <= 100, "Contact iterations must be in [1, 100]");
  require(nonNegative(fly_force) && nonNegative(bite_rate) && nonNegative(bite_distance), "Invalid fly or bite parameters");

  for (const auto& [name, m] : materials) {
    bool valid = std::visit([](const auto& material) { return material.valid(); }, m);
    require(valid, "Invalid material: " + name);
  }

  if (!ground_material.empty()) {
    auto it = materials.find(ground_material);
    require(it != materials.end() && std::holds_alternative<RigidMaterial>(it->second),
            "Ground material must be a RIGID material: " + ground_material);
  }

  std::set<std::string> ids;
  for (const auto& b : bodies) {
    require(!b.id.empty() && ids.insert(b.id).second, "Body IDs must be nonempty and unique");
    validateBody(b, *this);
  }
}
}
