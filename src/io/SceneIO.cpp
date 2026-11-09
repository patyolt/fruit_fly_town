#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace fft {
using json = nlohmann::json;
namespace {
Vec3 vec(const json& j) {
  if (!j.is_array() || j.size() != 3) throw std::runtime_error("Expected a vector of three numbers");
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}
json arr(const Vec3& v) { return {v.x(), v.y(), v.z()}; }
json quat(const Eigen::Quaterniond& q) { return {q.w(), q.x(), q.y(), q.z()}; }
void write(const std::string& path, const std::string& text) {
  auto parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) std::filesystem::create_directories(parent);
  std::ofstream f(path);
  if (!(f << text)) throw std::runtime_error("Cannot write " + path);
}
}

Scene parseScene(const json& j) {
  Scene s;
  json p = j.value("settings", json::object());
  s.frames = p.value("frames", s.frames);
  s.fps = p.value("fps", s.fps);
  s.timestep = p.value("timestep", s.timestep);
  s.ground_z = p.value("ground_z", s.ground_z);
  s.solver_iterations = p.value("solver_iterations", s.solver_iterations);
  if (p.contains("gravity")) s.gravity = vec(p["gravity"]);
  s.enable_fly = p.value("enable_fly", s.enable_fly);
  s.enable_biting = p.value("enable_biting", s.enable_biting);
  s.fly_force = p.value("fly_force", s.fly_force);
  s.bite_rate = p.value("bite_rate", s.bite_rate);
  s.bite_distance = p.value("bite_distance", s.bite_distance);
  json materials = j.value("physical_materials", json::object());
  for (const auto& [name, m] : materials.items()) {
    std::string type = m.value("type", "RIGID");
    if (type == "RIGID") {
      RigidMaterial r;
      r.density = m.value("density", r.density); r.friction = m.value("friction", r.friction); r.restitution = m.value("restitution", r.restitution);
      s.materials[name] = r;
    } else if (type == "FLUID") {
      FluidMaterial f;
      f.rest_density = m.value("density", f.rest_density); f.viscosity = m.value("viscosity", f.viscosity);
      f.smoothing_radius = m.value("smoothing_radius", f.smoothing_radius); f.iterations = m.value("iterations", f.iterations);
      s.materials[name] = f;
    } else if (type == "DEFORMABLE") {
      DeformableMaterial d;
      d.density = m.value("density", d.density); d.stiffness = m.value("stiffness", d.stiffness); d.damping = m.value("damping", d.damping);
      s.materials[name] = d;
    } else {
      throw std::runtime_error("Unknown material type: " + type);
    }
  }
  for (const auto& o : j.at("bodies")) {
    Body b;
    b.id = o.at("id");
    b.material = o.value("material", b.material);
    b.kind = o.value("kind", b.kind);
    b.shape = o.value("shape", b.shape);
    b.position = vec(o.at("position"));
    if (o.contains("velocity")) b.velocity = vec(o["velocity"]);
    if (o.contains("angular_velocity")) b.angular_velocity = vec(o["angular_velocity"]);
    if (o.contains("size")) b.size = vec(o["size"]);
    if (o.contains("rotation")) {
      const auto& q = o["rotation"];
      if (q.size() != 4) throw std::runtime_error("Rotation must be w,x,y,z");
      b.rotation = Eigen::Quaterniond(q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>());
    }
    b.radius = o.value("radius", b.radius);
    b.mass = o.value("mass", b.mass);
    b.friction = o.value("friction", b.friction);
    b.restitution = o.value("restitution", b.restitution);
    b.fixed = o.value("fixed", b.fixed);
    s.bodies.push_back(b);
  }
  s.validate();
  for (auto& b : s.bodies) b.rotation.normalize();
  return s;
}

json sceneToJson(const Scene& s) {
  json settings = {{"frames", s.frames}, {"fps", s.fps}, {"timestep", s.timestep}, {"gravity", arr(s.gravity)},
                   {"ground_z", s.ground_z}, {"solver_iterations", s.solver_iterations},
                   {"enable_fly", s.enable_fly}, {"enable_biting", s.enable_biting},
                   {"fly_force", s.fly_force}, {"bite_rate", s.bite_rate}, {"bite_distance", s.bite_distance}};
  json materials = json::object();
  for (const auto& [name, m] : s.materials) {
    if (auto* r = std::get_if<RigidMaterial>(&m))
      materials[name] = {{"type", "RIGID"}, {"density", r->density}, {"friction", r->friction}, {"restitution", r->restitution}};
    else if (auto* f = std::get_if<FluidMaterial>(&m))
      materials[name] = {{"type", "FLUID"}, {"density", f->rest_density}, {"viscosity", f->viscosity},
                         {"smoothing_radius", f->smoothing_radius}, {"iterations", f->iterations}};
    else if (auto* d = std::get_if<DeformableMaterial>(&m))
      materials[name] = {{"type", "DEFORMABLE"}, {"density", d->density}, {"stiffness", d->stiffness}, {"damping", d->damping}};
  }
  json bodies = json::array();
  for (const auto& b : s.bodies) {
    json o = {{"id", b.id}, {"kind", b.kind}, {"shape", b.shape}, {"position", arr(b.position)},
              {"rotation", quat(b.rotation)}, {"size", arr(b.size)}, {"radius", b.radius}, {"mass", b.mass},
              {"fixed", b.fixed}, {"friction", b.friction}, {"restitution", b.restitution},
              {"velocity", arr(b.velocity)}, {"angular_velocity", arr(b.angular_velocity)}};
    if (!b.material.empty()) o["material"] = b.material;
    bodies.push_back(o);
  }
  return {{"schema_version", 1}, {"settings", settings}, {"physical_materials", materials}, {"bodies", bodies}};
}

Scene loadScene(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("Cannot read scene: " + path);
  return parseScene(json::parse(f));
}

void saveScene(const Scene& s, const std::string& path) {
  s.validate();
  write(path, sceneToJson(s).dump(2) + "\n");
}

json snapshot(const Scene& s, int frame) {
  json bodies = json::array();
  for (const auto& b : s.bodies)
    bodies.push_back({{"id", b.id}, {"position", arr(b.position)}, {"rotation", quat(b.rotation)}, {"radius", b.radius}, {"mass", b.mass}});
  return {{"frame", frame}, {"bodies", bodies}};
}

json animationJson(const Scene& s, const std::string& module, json frames) {
  return {{"schema_version", 1}, {"fps", s.fps}, {"module", module}, {"frames", std::move(frames)}};
}

json simulate(const Scene& scene, const std::string& module) {
  Simulation sim(scene, module);
  json frames = json::array({snapshot(sim.world, 1)});
  for (int frame = 2; frame <= sim.world.frames; ++frame) {
    sim.advance(1.0 / sim.world.fps);
    frames.push_back(snapshot(sim.world, frame));
  }
  return animationJson(scene, module, frames);
}

std::string saveRun(const Scene& initial, const json& animation, const std::string& runsDir) {
  std::time_t now = std::time(nullptr);
  std::ostringstream stamp;
  stamp << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");
  std::filesystem::path dir = std::filesystem::path(runsDir) / stamp.str();
  for (int n = 2; std::filesystem::exists(dir); ++n) dir = std::filesystem::path(runsDir) / (stamp.str() + "_" + std::to_string(n));
  write((dir / "scene.json").string(), sceneToJson(initial).dump(2) + "\n");
  write((dir / "animation.json").string(), animation.dump());
  return dir.string();
}
}
