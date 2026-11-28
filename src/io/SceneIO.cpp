#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace fft {
using json = nlohmann::json;
namespace fs = std::filesystem;

// ---------------------------------------------------------------- small helpers
namespace {
Vec3 readVec3(const json& j) {
  if (!j.is_array() || j.size() != 3) throw std::runtime_error("Expected a vector of three numbers");
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

Eigen::Quaterniond readQuaternion(const json& q) {  // stored as w, x, y, z
  if (!q.is_array() || q.size() != 4) throw std::runtime_error("Rotation must be w,x,y,z");
  return {q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>()};
}

json toJson(const Vec3& v) { return {v.x(), v.y(), v.z()}; }
json toJson(const Eigen::Quaterniond& q) { return {q.w(), q.x(), q.y(), q.z()}; }

void writeText(const std::string& path, const std::string& text) {
  auto parent = fs::path(path).parent_path();
  if (!parent.empty()) fs::create_directories(parent);
  std::ofstream file(path);
  file << text;
  file.close();
  if (!file) throw std::runtime_error("Cannot write " + path);

  // Force the data onto the disk now. Without this, a WSL shutdown or crash shortly after
  // saving leaves the file empty (this happened to three runs on 9 November).
  int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    ::fsync(fd);
    ::close(fd);
  }
}

// ---------------------------------------------------------------- JSON -> Scene
// Every field is optional: a missing value keeps the default from Scene.hpp / Body.hpp.
void readSettings(const json& p, Scene& s) {
  s.frames = p.value("frames", s.frames);
  s.fps = p.value("fps", s.fps);
  s.timestep = p.value("timestep", s.timestep);
  if (p.contains("gravity")) s.gravity = readVec3(p["gravity"]);
  s.ground_z = p.value("ground_z", s.ground_z);
  s.solver_iterations = p.value("solver_iterations", s.solver_iterations);
  s.ground_material = p.value("ground_material", s.ground_material);
  s.sleeping = p.value("sleeping", s.sleeping);
  s.enable_fly = p.value("enable_fly", s.enable_fly);
  s.enable_biting = p.value("enable_biting", s.enable_biting);
  s.drifter_thrust = p.value("drifter_thrust", s.drifter_thrust);
  s.drifter_damping = p.value("drifter_damping", s.drifter_damping);
  s.thruster_min_thrust = p.value("thruster_min_thrust", s.thruster_min_thrust);
  s.thruster_max_thrust = p.value("thruster_max_thrust", s.thruster_max_thrust);
  s.thruster_flap_interval = p.value("thruster_flap_interval", s.thruster_flap_interval);
  s.fly_vision_range = p.value("fly_vision_range", s.fly_vision_range);
  s.fly_clear_range = p.value("fly_clear_range", s.fly_clear_range);
  s.fly_vision_noise = p.value("fly_vision_noise", s.fly_vision_noise);
  s.bite_rate = p.value("bite_rate", s.bite_rate);
  s.bite_distance = p.value("bite_distance", s.bite_distance);
}

Material readMaterial(const json& m) {
  std::string type = m.value("type", "RIGID");
  if (type == "RIGID") {
    RigidMaterial r;
    r.density = m.value("density", r.density);
    r.friction = m.value("friction", r.friction);
    r.static_friction = m.value("static_friction", r.friction);  // older files: same as friction
    r.restitution = m.value("restitution", r.restitution);
    r.rolling_resistance = m.value("rolling_resistance", r.rolling_resistance);
    return r;
  }
  if (type == "FLUID") {
    FluidMaterial f;
    f.rest_density = m.value("density", f.rest_density);
    f.viscosity = m.value("viscosity", f.viscosity);
    f.smoothing_radius = m.value("smoothing_radius", f.smoothing_radius);
    f.iterations = m.value("iterations", f.iterations);
    return f;
  }
  if (type == "DEFORMABLE") {
    DeformableMaterial d;
    d.density = m.value("density", d.density);
    d.youngs_modulus = m.value("youngs_modulus", m.value("stiffness", d.youngs_modulus));  // "stiffness": old name
    d.poisson_ratio = m.value("poisson_ratio", d.poisson_ratio);
    d.damping = m.value("damping", d.damping);
    d.mass_damping = m.value("mass_damping", d.mass_damping);
    d.yield_strength = m.value("yield_strength", d.yield_strength);
    d.hardening = m.value("hardening", d.hardening);
    d.friction = m.value("friction", d.friction);
    return d;
  }
  throw std::runtime_error("Unknown material type: " + type);
}

Body readBody(const json& o) {
  Body b;
  b.id = o.at("id");
  b.material = o.value("material", b.material);
  b.kind = o.value("kind", b.kind);
  b.shape = o.value("shape", b.shape);
  b.position = readVec3(o.at("position"));
  if (o.contains("rotation")) b.rotation = readQuaternion(o["rotation"]);
  if (o.contains("velocity")) b.velocity = readVec3(o["velocity"]);
  if (o.contains("angular_velocity")) b.angular_velocity = readVec3(o["angular_velocity"]);
  if (o.contains("size")) b.size = readVec3(o["size"]);
  b.radius = o.value("radius", b.radius);
  b.mass = o.value("mass", b.mass);
  b.friction = o.value("friction", b.friction);
  b.static_friction = o.value("static_friction", b.friction);  // older files: same as friction
  b.restitution = o.value("restitution", b.restitution);
  b.rolling_resistance = o.value("rolling_resistance", b.rolling_resistance);
  b.fixed = o.value("fixed", b.fixed);
  b.fly_type = o.value("fly_type", b.fly_type);
  return b;
}

// ---------------------------------------------------------------- Scene -> JSON
json settingsToJson(const Scene& s) {
  return {{"frames", s.frames},
          {"fps", s.fps},
          {"timestep", s.timestep},
          {"gravity", toJson(s.gravity)},
          {"ground_z", s.ground_z},
          {"solver_iterations", s.solver_iterations},
          {"ground_material", s.ground_material},
          {"sleeping", s.sleeping},
          {"enable_fly", s.enable_fly},
          {"enable_biting", s.enable_biting},
          {"drifter_thrust", s.drifter_thrust},
          {"drifter_damping", s.drifter_damping},
          {"thruster_min_thrust", s.thruster_min_thrust},
          {"thruster_max_thrust", s.thruster_max_thrust},
          {"thruster_flap_interval", s.thruster_flap_interval},
          {"fly_vision_range", s.fly_vision_range},
          {"fly_clear_range", s.fly_clear_range},
          {"fly_vision_noise", s.fly_vision_noise},
          {"bite_rate", s.bite_rate},
          {"bite_distance", s.bite_distance}};
}

json materialToJson(const Material& m) {
  if (auto* r = std::get_if<RigidMaterial>(&m))
    return {{"type", "RIGID"},
            {"density", r->density},
            {"friction", r->friction},
            {"static_friction", r->static_friction},
            {"restitution", r->restitution},
            {"rolling_resistance", r->rolling_resistance}};
  if (auto* f = std::get_if<FluidMaterial>(&m))
    return {{"type", "FLUID"},
            {"density", f->rest_density},
            {"viscosity", f->viscosity},
            {"smoothing_radius", f->smoothing_radius},
            {"iterations", f->iterations}};
  const auto& d = std::get<DeformableMaterial>(m);
  return {{"type", "DEFORMABLE"},          {"density", d.density},
          {"youngs_modulus", d.youngs_modulus}, {"poisson_ratio", d.poisson_ratio},
          {"damping", d.damping},               {"mass_damping", d.mass_damping},
          {"yield_strength", d.yield_strength}, {"hardening", d.hardening},
          {"friction", d.friction}};
}

json bodyToJson(const Body& b) {
  json o = {{"id", b.id},
            {"kind", b.kind},
            {"shape", b.shape},
            {"position", toJson(b.position)},
            {"rotation", toJson(b.rotation)},
            {"size", toJson(b.size)},
            {"radius", b.radius},
            {"mass", b.mass},
            {"fixed", b.fixed},
            {"friction", b.friction},
            {"static_friction", b.static_friction},
            {"restitution", b.restitution},
            {"rolling_resistance", b.rolling_resistance},
            {"velocity", toJson(b.velocity)},
            {"angular_velocity", toJson(b.angular_velocity)}};
  if (!b.material.empty()) o["material"] = b.material;
  if (b.kind == "fly") o["fly_type"] = b.fly_type;
  return o;
}
}  // namespace

// ---------------------------------------------------------------- scene files
Scene parseScene(const json& j) {
  Scene s;
  readSettings(j.value("settings", json::object()), s);
  json materials = j.value("physical_materials", json::object());
  for (const auto& [name, m] : materials.items()) s.materials[name] = readMaterial(m);
  for (const auto& o : j.at("bodies")) s.bodies.push_back(readBody(o));
  s.validate();
  for (auto& b : s.bodies) b.rotation.normalize();
  return s;
}

json sceneToJson(const Scene& s) {
  json materials = json::object();
  for (const auto& [name, m] : s.materials) materials[name] = materialToJson(m);
  json bodies = json::array();
  for (const auto& b : s.bodies) bodies.push_back(bodyToJson(b));
  return {{"schema_version", 1}, {"settings", settingsToJson(s)}, {"physical_materials", materials}, {"bodies", bodies}};
}

Scene loadScene(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read scene: " + path);
  return parseScene(json::parse(file));
}

void saveScene(const Scene& s, const std::string& path) {
  s.validate();
  writeText(path, sceneToJson(s).dump(2) + "\n");
}

// ---------------------------------------------------------------- animation and runs
json snapshot(const Scene& s, int frame, double time) {
  json bodies = json::array();
  for (const auto& b : s.bodies)
    bodies.push_back({{"id", b.id},
                      {"position", toJson(b.position)},
                      {"rotation", toJson(b.rotation)},
                      {"radius", b.removed ? 0. : b.radius},  // eaten fruit: drawn with radius 0
                      {"mass", b.mass}});
  return {{"frame", frame}, {"time", time}, {"bodies", bodies}};
}

json animationJson(const Scene& s, const std::string& module, json frames) {
  return {{"schema_version", 1},
          {"fps", s.fps},
          {"timestep", s.timestep},
          {"module", module},
          {"frames", std::move(frames)}};
}

json simulate(const Scene& scene, const std::string& module) {
  Simulation sim(scene, module);
  json frames = json::array({snapshot(sim.world, 1, sim.time())});  // frame 1 is the start state
  for (int frame = 2; frame <= sim.world.frames; ++frame) {
    sim.advanceTo((frame - 1.0) / sim.world.fps);  // nearest whole step to the frame's time
    frames.push_back(snapshot(sim.world, frame, sim.time()));
  }
  return animationJson(scene, module, frames);
}

void writeRun(const Scene& initial, const json& animation, const std::string& dir) {
  writeText((fs::path(dir) / "scene.json").string(), sceneToJson(initial).dump(2) + "\n");
  writeText((fs::path(dir) / "animation.json").string(), animation.dump());
}

std::string saveRun(const Scene& initial, const json& animation, const std::string& runsDir) {
  std::time_t now = std::time(nullptr);
  std::ostringstream stamp;
  stamp << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");

  // Two runs in the same second get _2, _3, ... so nothing is overwritten.
  fs::path dir = fs::path(runsDir) / stamp.str();
  for (int n = 2; fs::exists(dir); ++n) dir = fs::path(runsDir) / (stamp.str() + "_" + std::to_string(n));

  writeRun(initial, animation, dir.string());
  return dir.string();
}
}
