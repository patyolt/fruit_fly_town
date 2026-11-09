#include "fft/model/Scene.hpp"
#include <cmath>
#include <set>
#include <stdexcept>
namespace fft {
namespace {
void require(bool ok, const std::string& message) { if (!ok) throw std::runtime_error(message); }
bool finite(double x) { return std::isfinite(x); }
}
void Scene::validate() const {
  require(fps >= 1 && fps <= 240 && frames >= 1, "Invalid fps or frame count");
  require(finite(timestep) && timestep >= 1e-6 && timestep <= .1, "Timestep must be in [1e-6, 0.1]");
  require(gravity.allFinite() && finite(ground_z), "Invalid gravity or ground height");
  require(solver_iterations >= 1 && solver_iterations <= 100, "Contact iterations must be in [1, 100]");
  require(finite(fly_force) && fly_force >= 0 && finite(bite_rate) && bite_rate >= 0 && finite(bite_distance) && bite_distance >= 0,
          "Invalid fly or bite parameters");
  for (const auto& [name, m] : materials)
    require(std::visit([](const auto& x) { return x.valid(); }, m), "Invalid material: " + name);
  std::set<std::string> ids;
  for (const auto& b : bodies) {
    require(!b.id.empty() && ids.insert(b.id).second, "Body IDs must be nonempty and unique");
    require(b.material.empty() || materials.contains(b.material), b.id + ": unknown material " + b.material);
    require(b.shape == "sphere" || b.shape == "box", b.id + ": shape must be sphere or box");
    require(b.kind == "rigid" || b.kind == "fruit" || b.kind == "fly", b.id + ": kind must be rigid, fruit or fly");
    require(b.position.allFinite() && b.velocity.allFinite() && b.angular_velocity.allFinite() &&
            b.rotation.coeffs().allFinite() && b.rotation.norm() > 1e-8, b.id + ": invalid pose or velocity");
    require(b.size.allFinite() && b.size.minCoeff() > 0 && finite(b.radius) && b.radius > 0, b.id + ": size and radius must be positive");
    require(finite(b.mass) && b.mass > 0, b.id + ": mass must be positive");
    require(finite(b.friction) && b.friction >= 0 && b.restitution >= 0 && b.restitution <= 1, b.id + ": invalid friction or restitution");
  }
}}
