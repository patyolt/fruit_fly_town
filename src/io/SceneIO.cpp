#include "fft/io/SceneIO.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/model/TowerTown.hpp"
#include "fft/model/Village.hpp"
#include "fft/io/FluidSceneIO.hpp"
#include "fft/io/WaterFrames.hpp"
#include "fft/model/Simulation.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <ctime>
#include <iostream>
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
  s.super_fly_radius = p.value("super_fly_radius", s.super_fly_radius);
  s.fly_start_time = p.value("fly_start_time", s.fly_start_time);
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
  b.spawn_time = o.value("spawn_time", b.spawn_time);
  b.super = o.value("super", b.super);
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
          {"super_fly_radius", s.super_fly_radius},
          {"fly_start_time", s.fly_start_time},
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
  if (b.spawn_time > 0) o["spawn_time"] = b.spawn_time;
  if (b.super) o["super"] = true;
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

// Level pads under the village (LakeTerrain::Pad): a building or prop gets its footprint plus a
// margin (houses 1 m with a 3.5 m apron, props 0.75 m with 1.5 m), a foot bridge none but a
// small "bank" pad under each abutment, both at the higher bank. Entries with an explicit "z"
// get none. Returns, per entry, the index of its (first) pad in `pads`, or -1; `owner`: the
// entry of each added pad.
constexpr double kPi = 3.14159265358979323846;
std::vector<int> villagePads(const json& list, std::vector<LakeTerrain::Pad>& pads, std::vector<int>& owner) {
  if (!list.is_array()) throw std::runtime_error("\"village\" must be a list");
  std::vector<int> first;
  for (size_t k = 0; k < list.size(); ++k) {
    const json& e = list[k];
    if (e.contains("z")) {
      first.push_back(-1);
      continue;
    }
    Village::Kind kind = Village::kind(e.at("kind").get<std::string>());
    const json& p = e.at("position");
    if (!p.is_array() || p.size() != 2) throw std::runtime_error("village position must be [x, y]");
    Village::Building building = Village::make(kind, e.value("variant", 0), e.value("parameter", 0.));
    LakeTerrain::Pad pad;
    pad.x = p[0].get<double>(), pad.y = p[1].get<double>();
    pad.yaw = e.value("yaw_degrees", 0.) * kPi / 180;
    first.push_back(int(pads.size()));
    if (kind == Village::Kind::FootBridge) {
      // Abutments: 1.2 m long, beyond the girders' span, at local x = +-(halfX - 0.6).
      pad.halfX = .6 + .3, pad.halfY = building.halfY + .3, pad.apron = 1.5, pad.bank = true;
      pad.group = int(k);
      for (int side : {-1, 1}) {
        LakeTerrain::Pad abutment = pad;
        double along = side * (building.halfX - .6);
        abutment.x += along * std::cos(pad.yaw), abutment.y += along * std::sin(pad.yaw);
        pads.push_back(abutment), owner.push_back(int(k));
      }
      continue;
    }
    double margin = Village::isHouse(kind) ? 1 : .75;
    pad.halfX = building.halfX + margin, pad.halfY = building.halfY + margin;
    pad.apron = Village::isHouse(kind) ? 3.5 : 1.5;
    pads.push_back(pad), owner.push_back(int(k));
  }
  return first;
}

// Village buildings and props (Village), one bond group each: house<k> or prop<k>, k = the
// entry's index in the list. Each stands at "z" if given, else (four_rivers_v1) on its level pad
// (`pad`: villagePads), else on ground_z. "fruit": n puts a fruit on each of its first n sills.
void addVillage(Scene& s, const json& list, const std::vector<int>& pad) {
  Village::addMaterials(s);
  for (size_t k = 0; k < list.size(); ++k) {
    const json& e = list[k];
    Village::Kind kind = Village::kind(e.at("kind").get<std::string>());
    const json& p = e.at("position");
    double x = p[0].get<double>(), y = p[1].get<double>();
    double z = e.contains("z") ? e.at("z").get<double>()
               : s.lakeTerrain ? (pad[k] >= 0 ? LakeTerrain::pads()[pad[k]].z : LakeTerrain::sample(x, y).bed)
                               : s.ground_z;
    double yaw = e.value("yaw_degrees", 0.) * kPi / 180;
    Village::Building building = Village::make(kind, e.value("variant", 0), e.value("parameter", 0.));
    std::string group = (Village::isHouse(kind) ? "house" : "prop") + std::to_string(k);
    for (Body& b : Village::bodies(building, group, {x, y, z}, yaw)) s.bodies.push_back(std::move(b));
    // Fruit like the showcase's fruit-tower* (0.22 m, 40.1 kg) on the sills, which are made for
    // a 0.2 m fruit: 2 cm higher, so it rests on the sill.
    int fruit = e.value("fruit", 0);
    if (fruit < 0 || size_t(fruit) > building.sills.size())
      throw std::runtime_error("village entry " + std::to_string(k) + ": \"fruit\" must be 0.." +
                               std::to_string(building.sills.size()) + " (its sills)");
    Eigen::Matrix3d turn = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
    for (int i = 0; i < fruit; ++i) {
      Body b;
      b.id = "fruit-" + group + "-" + std::to_string(i);
      b.kind = "fruit", b.shape = "sphere", b.radius = .22, b.mass = 40.1;
      b.position = Vec3(x, y, z) + turn * (building.sills[i].position + Vec3(0, 0, .22 - .2));
      s.bodies.push_back(b);
    }
  }
}

// "roads": [{"points": [[x, y], ...], "width": w}, ...]
void readRoads(const json& list, Scene& s) {
  if (!list.is_array()) throw std::runtime_error("\"roads\" must be a list");
  for (const json& r : list) {
    Scene::Road road;
    road.width = r.value("width", road.width);
    if (!std::isfinite(road.width) || road.width <= 0) throw std::runtime_error("road width must be positive");
    for (const json& p : r.at("points")) {
      if (!p.is_array() || p.size() != 2) throw std::runtime_error("road points must be [x, y]");
      road.points.push_back({p[0].get<double>(), p[1].get<double>()});
    }
    if (road.points.size() < 2) throw std::runtime_error("a road needs at least two points");
    s.roads.push_back(road);
  }
}

std::vector<LakeTerrain::Strip> roadStrips(const Scene& s) {
  std::vector<LakeTerrain::Strip> out;
  for (const auto& r : s.roads)
    for (size_t k = 0; k + 1 < r.points.size(); ++k)
      out.push_back({r.points[k][0], r.points[k][1], r.points[k + 1][0], r.points[k + 1][1], r.width / 2});
  return out;
}

// Pads of a saved run (terrain_options.pads, written by sceneToJson): exact internal values.
LakeTerrain::Pad readPad(const json& p) {
  LakeTerrain::Pad pad;
  pad.x = p.at("centre").at(0), pad.y = p.at("centre").at(1), pad.yaw = p.value("yaw", 0.);
  pad.halfX = p.at("half_size").at(0), pad.halfY = p.at("half_size").at(1);
  pad.apron = p.value("apron", pad.apron), pad.bank = p.value("bank", false), pad.group = p.value("group", -1);
  return pad;
}
json padToJson(const LakeTerrain::Pad& pad) {
  return {{"centre", {pad.x, pad.y}}, {"yaw", pad.yaw}, {"half_size", {pad.halfX, pad.halfY}},
          {"apron", pad.apron},       {"bank", pad.bank}, {"group", pad.group}};
}
}  // namespace

// ---------------------------------------------------------------- scene files
Scene parseScene(const json& j, const std::string& directory) {
  Scene s;
  if (j.contains("terrain")) {
    if (j.at("terrain") != "four_rivers_v1") throw std::runtime_error("Unknown terrain preset");
    s.lakeTerrain = true;
  }
  double waterfallDrop = 10, lakeScale = 1;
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
    if (options.contains("lake_scale")) {
      if (!options.at("lake_scale").is_number())
        throw std::runtime_error("terrain_options.lake_scale must be a number");
      lakeScale = options.at("lake_scale").get<double>();
    }
    if (!std::isfinite(lakeScale) || lakeScale < .4 || lakeScale > 1)
      throw std::runtime_error("terrain_options.lake_scale must be within 0.4..1");
  }
  if (j.contains("roads")) readRoads(j.at("roads"), s);
  std::vector<LakeTerrain::Pad> pads;
  if (j.contains("terrain_options") && j.at("terrain_options").contains("pads"))
    for (const json& p : j.at("terrain_options").at("pads")) pads.push_back(readPad(p));
  size_t explicitPads = pads.size();
  std::vector<int> villagePad, padOwner;
  if (j.contains("village")) villagePad = villagePads(j.at("village"), pads, padOwner);
  // Set before water parsing, tower construction or validation can sample terrain.
  if (s.lakeTerrain) {
    LakeTerrain::setWaterfallDrop(waterfallDrop), LakeTerrain::setLakeScale(lakeScale);
    LakeTerrain::setSites(pads, roadStrips(s));
  }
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
  if (j.contains("village")) addVillage(s, j.at("village"), villagePad);
  if (s.lakeTerrain && !pads.empty()) {
    // Tell the scene author about pads that could not be made level (water, towers) and about
    // the trees whose trunk stands on a pad or its apron (the ground moved under them).
    const auto& resolved = LakeTerrain::pads();
    for (size_t k = 0; k < resolved.size(); ++k) {
      if (resolved[k].level) continue;
      std::cerr << "Warning: level pad " << k;
      if (k >= explicitPads) std::cerr << " (village entry " << padOwner[k - explicitPads] << ")";
      std::cerr << " at (" << resolved[k].x << ", " << resolved[k].y << ") is not level (off by up to "
                << (resolved[k].error > 1e6 ? std::string("a wet cell") : std::to_string(resolved[k].error) + " m")
                << "): keep its rectangle 3.5 m from water (bridge abutments 1.5 m) and 15 m from the tower centres\n";
    }
    for (const Body& b : s.bodies) {
      if (b.id.rfind("tree-", 0) != 0) continue;
      for (size_t k = 0; k < resolved.size(); ++k) {
        const auto& pad = resolved[k];
        double dx = b.position.x() - pad.x, dy = b.position.y() - pad.y, c = std::cos(pad.yaw), n = std::sin(pad.yaw);
        double u = std::max(0., std::abs(dx * c + dy * n) - pad.halfX), v = std::max(0., std::abs(dy * c - dx * n) - pad.halfY);
        if (std::hypot(u, v) < pad.apron + .5)
          std::cerr << "Warning: " << b.id << " stands on level pad " << k << " or its apron; remove or move it\n";
      }
    }
  }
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
    json options = json::object();
    if (LakeTerrain::waterfallDrop() != 10) options["waterfall_drop"] = LakeTerrain::waterfallDrop();
    if (LakeTerrain::lakeScale() != 1) options["lake_scale"] = LakeTerrain::lakeScale();
    if (!LakeTerrain::pads().empty()) {  // the village's pads, as the saved bodies stand on them
      json pads = json::array();
      for (const auto& pad : LakeTerrain::pads()) pads.push_back(padToJson(pad));
      options["pads"] = pads;
    }
    if (!options.empty()) j["terrain_options"] = options;
  }
  if (!s.roads.empty()) {
    json roads = json::array();
    for (const auto& r : s.roads) {
      json points = json::array();
      for (const auto& p : r.points) points.push_back({p[0], p[1]});
      roads.push_back({{"points", points}, {"width", r.width}});
    }
    j["roads"] = roads;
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
                      {"radius", b.removed && !b.waiting ? 0. : b.radius},  // eaten fruit: drawn with radius 0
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
