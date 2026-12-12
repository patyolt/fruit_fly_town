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
  require(nonNegative(b.spawn_time), id + ": spawn_time must be >= 0");
  require(!b.super || b.kind == "fruit", id + ": only a fruit can be super");
  require(b.kind != "fly" || b.fly_type == "thruster" || b.fly_type == "drifter", id + ": fly_type must be thruster or drifter");
  if (!b.material.empty() && std::holds_alternative<DeformableMaterial>(s.materials.at(b.material)))
    require(b.kind == "fruit" && b.shape == "sphere", id + ": a DEFORMABLE material is for soft fruit: kind fruit, shape sphere");
  require(b.material.empty() || !std::holds_alternative<FluidMaterial>(s.materials.at(b.material)),
          id + ": a FLUID material cannot be a body's material (water is the scene's \"water\" section)");
}
}  // namespace

void Scene::validate() const {
  require(fps >= 1 && fps <= 240 && frames >= 1, "Invalid fps or frame count");
  require(finite(timestep) && timestep >= 1e-6 && timestep <= .1, "Timestep must be in [1e-6, 0.1]");
  require(gravity.allFinite() && finite(ground_z), "Invalid gravity or ground height");
  require(nonNegative(bond_strength), "bond_strength must be >= 0");
  require(rigid_substeps >= 1 && rigid_substeps <= 16, "rigid_substeps must be in [1, 16]");
  require(solver_iterations >= 1 && solver_iterations <= 100, "Contact iterations must be in [1, 100]");
  require(nonNegative(bite_rate) && nonNegative(bite_distance) && positive(super_fly_radius), "Invalid bite parameters");
  require(nonNegative(fly_start_time), "fly_start_time must be >= 0");
  require(positive(drifter_damping), "Drifter damping must be > 0");
  require(nonNegative(drifter_thrust) && nonNegative(thruster_min_thrust) && thruster_max_thrust >= thruster_min_thrust &&
              finite(thruster_max_thrust) && positive(thruster_flap_interval),
          "Fly thrust: need drifter thrust >= 0, 0 <= thruster min <= max, flap interval > 0");
  require(nonNegative(fly_clear_range) && finite(fly_vision_range) && fly_vision_range >= fly_clear_range &&
              nonNegative(fly_vision_noise),
          "Fly vision: need 0 <= clear range <= vision range and noise >= 0");

  for (const auto& [name, m] : materials) {
    bool valid = std::visit([](const auto& material) { return material.valid(); }, m);
    require(valid, "Invalid material: " + name);
  }

  if (!ground_material.empty()) {
    auto it = materials.find(ground_material);
    require(it != materials.end() && std::holds_alternative<RigidMaterial>(it->second),
            "Ground material must be a RIGID material: " + ground_material);
  }

  require(fruit_mesh_refinement >= 0 && fruit_mesh_refinement <= 3 && fruit_mesh_layers >= 1 && fruit_mesh_layers <= 6,
          "Fruit mesh: refinement 0..3, layers 1..6");
  if (water) {
    require(water->material.valid(), "Invalid water material");
    require(lakeTerrain || !water->solids.empty(), "Water needs a basin (solids)");
    require((water->waterMax - water->waterMin).minCoeff() > 0, "Water block: max must exceed min");
  }

  std::set<std::string> ids;
  for (const auto& b : bodies) {
    require(!b.id.empty() && ids.insert(b.id).second, "Body IDs must be nonempty and unique");
    validateBody(b, *this);
  }
}
}
