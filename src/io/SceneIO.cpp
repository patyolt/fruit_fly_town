#include "fft/io/SceneIO.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/model/TowerTown.hpp"
#include "fft/io/FluidSceneIO.hpp"
#include "fft/io/WaterFrames.hpp"
#include "fft/model/Simulation.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <ctime>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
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
  s.bond_strength = p.value("bond_strength", s.bond_strength);
  s.rigid_substeps = p.value("rigid_substeps", s.rigid_substeps);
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
  s.fruit_mesh_refinement = p.value("fruit_mesh_refinement", s.fruit_mesh_refinement);
  s.fruit_mesh_layers = p.value("fruit_mesh_layers", s.fruit_mesh_layers);
  s.water_on_gpu = p.value("water_on_gpu", s.water_on_gpu);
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
  b.bond_group = o.value("bond_group", b.bond_group);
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
          {"bond_strength", s.bond_strength},
          {"rigid_substeps", s.rigid_substeps},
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
          {"bite_distance", s.bite_distance},
          {"fruit_mesh_refinement", s.fruit_mesh_refinement},
          {"fruit_mesh_layers", s.fruit_mesh_layers},
          {"water_on_gpu", s.water_on_gpu}};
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
  if (!b.bond_group.empty()) o["bond_group"] = b.bond_group;
  return o;
}

// The showcase's tower houses (TowerTown) as rigid boxes, every tower one bond group: brick
// (1900 kg/m^3) and timber (700 kg/m^3). A saved run lists them as ordinary bodies.
void addTowers(Scene& s) {
  if (!s.lakeTerrain) throw std::runtime_error("\"towers\" needs the four_rivers_v1 terrain");
  RigidMaterial brick, wood;
  brick.density = 1900, brick.friction = .6, brick.static_friction = .8, brick.restitution = .05;
  wood.density = 700, wood.friction = .4, wood.static_friction = .6, wood.restitution = .1;
  s.materials.try_emplace("tower_brick", brick);
  s.materials.try_emplace("tower_wood", wood);
  TowerTown town;
  for (size_t t = 0; t < town.towers.size(); ++t) {
    TowerTown::Parts parts = town.partsForTower(t);
    auto add = [&](const TowerTown::Box& box, const char* kind, const char* material, double density, size_t k) {
      Body b;
      b.id = "tower" + std::to_string(t) + "-" + kind + std::to_string(k);
      b.shape = "box", b.material = material, b.bond_group = "tower" + std::to_string(t);
      b.position = box.centre, b.size = box.size;
      b.rotation = Eigen::AngleAxisd(box.rotation.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(box.rotation.y(), Vec3::UnitY()) *
                   Eigen::AngleAxisd(box.rotation.x(), Vec3::UnitX());
      b.mass = density * box.size.prod();
      s.bodies.push_back(b);
    };
    for (size_t k = 0; k < parts.bricks.size(); ++k) add(parts.bricks[k], "b", "tower_brick", brick.density, k);
    for (size_t k = 0; k < parts.timber.size(); ++k) add(parts.timber[k], "t", "tower_wood", wood.density, k);
  }
}
}  // namespace

// ---------------------------------------------------------------- scene files
Scene parseScene(const json& j, const std::string& directory) {
  Scene s;
  if (j.contains("terrain")) {
    if (j.at("terrain") != "four_rivers_v1") throw std::runtime_error("Unknown terrain preset");
    s.lakeTerrain = true;
  }
  double waterfallDrop = 10;
  if (j.contains("terrain_options")) {
    if (!s.lakeTerrain) throw std::runtime_error("terrain_options requires four_rivers_v1 terrain");
    const auto& options = j.at("terrain_options");
    if (!options.is_object()) throw std::runtime_error("terrain_options must be an object");
    if (options.contains("waterfall_drop")) {
      if (!options.at("waterfall_drop").is_number())
        throw std::runtime_error("terrain_options.waterfall_drop must be a number");
      waterfallDrop = options.at("waterfall_drop").get<double>();
    }
    if (!std::isfinite(waterfallDrop) || waterfallDrop < 6 || waterfallDrop > 20)
      throw std::runtime_error("terrain_options.waterfall_drop must be within 6..20 metres");
  }
  // Set before water parsing, tower construction or validation can sample terrain.
  if (s.lakeTerrain) LakeTerrain::setWaterfallDrop(waterfallDrop);
  readSettings(j.value("settings", json::object()), s);
  // Water: the fluid-scene format inline, or the path of a fluid scene file (relative to the
  // scene file). Its time settings and gravity are replaced by the scene's.
  if (j.contains("water") && !j["water"].is_null()) {
    const json& w = j["water"];
    s.water = w.is_string() ? loadFluidScene((fs::path(directory) / w.get<std::string>()).string())
                            : parseFluidScene(w, fs::path(directory));
    s.water->fps = s.fps, s.water->timestep = s.timestep, s.water->gravity = s.gravity, s.water->groundZ = s.ground_z;
  }
  json materials = j.value("physical_materials", json::object());
  for (const auto& [name, m] : materials.items()) s.materials[name] = readMaterial(m);
  for (const auto& o : j.at("bodies")) s.bodies.push_back(readBody(o));
  if (j.value("towers", false)) addTowers(s);
  s.validate();
  for (auto& b : s.bodies) b.rotation.normalize();
  return s;
}

json sceneToJson(const Scene& s) {
  json materials = json::object();
  for (const auto& [name, m] : s.materials) materials[name] = materialToJson(m);
  json bodies = json::array();
  for (const auto& b : s.bodies) bodies.push_back(bodyToJson(b));
  json j = {{"schema_version", 1}, {"settings", settingsToJson(s)}, {"physical_materials", materials}, {"bodies", bodies}};
  if (s.lakeTerrain) {
    j["terrain"] = "four_rivers_v1";
    if (LakeTerrain::waterfallDrop() != 10)
      j["terrain_options"] = {{"waterfall_drop", LakeTerrain::waterfallDrop()}};
  }
  if (s.water) j["water"] = fluidSceneToJson(*s.water);  // inline, so the file is self-contained
  return j;
}

Scene loadScene(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read scene: " + path);
  return parseScene(json::parse(file), fs::path(path).parent_path().string());
}

void saveScene(const Scene& s, const std::string& path) {
  s.validate();
  writeText(path, sceneToJson(s).dump(2) + "\n");
}

// ---------------------------------------------------------------- animation and runs
json snapshot(const Scene& s, int frame, double time) {
  json bodies = json::array();
  for (const auto& b : s.bodies)
    if (b.kind != "basin") bodies.push_back({{"id", b.id},
                      {"position", toJson(b.position)},
                      {"rotation", toJson(b.rotation)},
                      {"radius", b.removed ? 0. : b.radius},  // eaten fruit: drawn with radius 0
                      {"mass", b.mass}});
  return {{"frame", frame}, {"time", time}, {"bodies", bodies}};
}

json snapshot(const Simulation& sim, int frame) {
  json j = snapshot(sim.world, frame, sim.time());
  if (sim.soft) {
    json soft = json::array();
    for (const auto& f : sim.soft->fruits) {
      json vertices = json::array();
      for (const Vec3& p : f.mesh.x) vertices.insert(vertices.end(), {float(p.x()), float(p.y()), float(p.z())});
      soft.push_back({{"id", sim.world.bodies[f.body].id}, {"vertices", vertices}});
    }
    j["soft"] = soft;
  }
  return j;
}

json animationJson(const Scene& s, const std::string& module, json frames) {
  return {{"schema_version", 1},
          {"fps", s.fps},
          {"timestep", s.timestep},
          {"module", module},
          {"frames", std::move(frames)}};
}

// Scenes with more bodies than this (the showcase's tower bricks) write sparse animations:
// after frame 1, a frame lists only the bodies that moved since they were last listed. Bodies
// in a resting pile creep by tiny amounts every step; listing those would store most bricks in
// every frame, so a body counts as moved beyond kSparseMove (m, and quaternion components).
constexpr size_t kSparseBodies = 2000;
constexpr double kSparseMove = 1e-3;

static bool movedSince(const json& now, const json& last) {
  if (last.is_null() || now["radius"] != last["radius"] || now["mass"] != last["mass"]) return true;
  for (const char* key : {"position", "rotation"})
    for (size_t k = 0; k < now[key].size(); ++k)
      if (std::abs(now[key][k].get<double>() - last[key][k].get<double>()) > kSparseMove) return true;
  return false;
}

// Simulates frames 1..N and hands each to `emit` as soon as it is made; returns whether the
// frames are sparse.
static bool simulateFrames(const Scene& scene, const std::string& module, const std::string& waterFile,
                           const std::function<void(json)>& emit) {
  Simulation sim(scene, module);
  std::unique_ptr<WaterFrameWriter> water;
  if (sim.water && !waterFile.empty()) water = std::make_unique<WaterFrameWriter>(waterFile);
  json first = snapshot(sim, 1);  // frame 1 is the start state
  bool sparse = sim.world.bodies.size() > kSparseBodies;
  std::map<std::string, json> listed;  // sparse: each body as last listed
  if (sparse)
    for (const json& b : first["bodies"]) listed[b["id"].get<std::string>()] = b;
  emit(std::move(first));
  if (water) water->append(captureWater(*sim.water->solver));
  for (int frame = 2; frame <= sim.world.frames; ++frame) {
    sim.advanceTo((frame - 1.0) / sim.world.fps);  // nearest whole step to the frame's time
    json j = snapshot(sim, frame);
    if (sparse) {
      json changed = json::array();
      for (json& b : j["bodies"]) {
        json& last = listed[b["id"].get<std::string>()];
        if (movedSince(b, last)) last = b, changed.push_back(std::move(b));
      }
      j["bodies"] = std::move(changed);
    }
    emit(std::move(j));
    if (water) water->append(captureWater(*sim.water->solver));
  }
  return sparse;
}

json simulate(const Scene& scene, const std::string& module, const std::string& waterFile) {
  json frames = json::array();
  bool sparse = simulateFrames(scene, module, waterFile, [&](json f) { frames.push_back(std::move(f)); });
  json animation = animationJson(scene, module, std::move(frames));
  if (sparse) animation["sparse"] = true;
  return animation;
}

// Everything of a run but its animation.
static void writeRunInputs(const Scene& initial, const std::string& dir) {
  if (initial.lakeTerrain) {
    LakeTerrain::writeMesh((fs::path(dir) / "terrain.json").string());
    bool physical = std::any_of(initial.bodies.begin(), initial.bodies.end(),
                                [](const Body& b) { return b.bond_group.rfind("tower", 0) == 0; });
    if (!physical) TowerTown{}.write((fs::path(dir) / "towers.json").string());  // the static model
  }
  writeText((fs::path(dir) / "scene.json").string(), sceneToJson(initial).dump(2) + "\n");
}

void writeRun(const Scene& initial, const json& animation, const std::string& dir) {
  writeRunInputs(initial, dir);
  writeText((fs::path(dir) / "animation.json").string(), animation.dump());
}

void simulateRun(const Scene& scene, const std::string& module, const std::string& dir) {
  writeRunInputs(scene, dir);
  // The animation object with its frames written one by one into "frames"; "sparse" goes after
  // them, once it is known.
  std::string head = animationJson(scene, module, json::array()).dump();
  size_t at = head.find("\"frames\":[]");
  if (at == std::string::npos) throw std::runtime_error("animation header without frames");
  std::ofstream out(fs::path(dir) / "animation.json", std::ios::binary);
  if (!out) throw std::runtime_error("Cannot write animation of run " + dir);
  out << head.substr(0, at) << "\"frames\":[";
  bool firstFrame = true;
  bool sparse = simulateFrames(scene, module, (fs::path(dir) / "water.bin").string(), [&](json f) {
    out << (firstFrame ? "" : ",") << f.dump();
    firstFrame = false;
  });
  out << "]" << (sparse ? ",\"sparse\":true" : "") << head.substr(at + std::string("\"frames\":[]").size());
  if (!out) throw std::runtime_error("Cannot write animation of run " + dir);
}

std::string newRunDir(const std::string& runsDir) {
  std::time_t now = std::time(nullptr);
  std::ostringstream stamp;
  stamp << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");
  // Two runs in the same second get _2, _3, ... so nothing is overwritten.
  fs::path dir = fs::path(runsDir) / stamp.str();
  for (int n = 2; fs::exists(dir); ++n) dir = fs::path(runsDir) / (stamp.str() + "_" + std::to_string(n));
  fs::create_directories(dir);
  return dir.string();
}

std::string saveRun(const Scene& initial, const json& animation, const std::string& runsDir) {
  std::string dir = newRunDir(runsDir);
  writeRun(initial, animation, dir);
  return dir;
}
}
