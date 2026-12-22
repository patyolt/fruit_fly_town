#include "fft/io/FluidSceneIO.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
namespace fft {
namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {
Vec3 readVec3(const json& j) { return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()}; }

// The "spray" section (FluidSolver::Spray): every number by its JSON key.
template <class Visit>
void sprayFields(FluidSolver::Spray& p, Visit visit) {
  visit("surface_tension", p.surfaceTension), visit("curvature_bound", p.curvatureBound), visit("air_density", p.airDensity), visit("air_viscosity", p.airViscosity);
  visit("water_viscosity", p.waterViscosity), visit("aero_efficiency", p.aeroEfficiency);
  visit("collision_efficiency", p.collisionEfficiency), visit("relax_time", p.relaxTime);
  visit("weber_critical", p.weberCritical), visit("splash_critical", p.splashCritical);
  visit("split_density", p.splitDensity), visit("split_exposure", p.splitExposure), visit("contact_density", p.contactDensity);
  visit("merge_density", p.mergeDensity), visit("merge_energy", p.mergeEnergy), visit("merge_time", p.mergeTime);
  visit("min_parcel_fraction", p.minParcelFraction), visit("min_diameter", p.minDiameter), visit("max_shed", p.maxShed);
  visit("max_diameter", p.maxDiameter);
  visit("eject_fraction", p.ejectFraction), visit("restitution", p.restitution);
  visit("coalescence_efficiency", p.coalescenceEfficiency), visit("merge_distance", p.mergeDistance), visit("mist_time", p.mistTime);
}

json readJson(const fs::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read " + path.string());
  return json::parse(file);
}
}  // namespace

FluidScene loadFluidScene(const std::string& file) {
  fs::path path(file);
  return parseFluidScene(readJson(path), path.parent_path(), path.string());
}

FluidScene parseFluidScene(const json& j, const fs::path& directory, const std::string& name) {
  fs::path path = fs::path(name);  // only for error messages
  FluidScene s;
  s.source = j;

  json settings = j.value("settings", json::object());
  s.fps = settings.value("fps", s.fps);
  s.timestep = settings.value("timestep", s.timestep);
  if (settings.contains("gravity")) s.gravity = readVec3(settings["gravity"]);
  s.groundZ = settings.value("ground_z", s.groundZ);
  s.removeWaterBeyond = settings.value("remove_water_beyond", s.removeWaterBeyond);

  json m = j.value("material", json::object());
  s.material.rest_density = m.value("density", s.material.rest_density);
  s.material.viscosity = m.value("viscosity", s.material.viscosity);
  s.material.smoothing_radius = m.value("smoothing_radius", s.material.smoothing_radius);
  s.material.iterations = m.value("iterations", s.material.iterations);
  if (!s.material.valid()) throw std::runtime_error("Invalid fluid material in " + path.string());

  // Optional PBF tuning; defaults are FluidSolver::Tuning's (found for h = 0.1 m).
  json t = j.value("tuning", json::object());
  s.tuning.relaxation = t.value("epsilon", s.tuning.relaxation);
  s.tuning.tensileStrength = t.value("k", s.tuning.tensileStrength);
  s.tuning.tensileDistance = t.value("delta_q", s.tuning.tensileDistance);
  s.tuning.tensileExponent = t.value("n", s.tuning.tensileExponent);
  s.tuning.bodyCoupling = t.value("body_coupling", s.tuning.bodyCoupling);
  s.tuning.groundFriction = t.value("ground_friction", s.tuning.groundFriction);
  s.tuning.deformableSampling = t.value("deformable_sampling", s.tuning.deformableSampling);
  s.tuning.cohesion = t.value("cohesion", s.tuning.cohesion);
  s.tuning.cohesionExponent = t.value("cohesion_exponent", s.tuning.cohesionExponent);
  s.tuning.cohesionReferenceTimestep = t.value("cohesion_reference_timestep", s.tuning.cohesionReferenceTimestep);
  if (s.tuning.cohesion < 0 || s.tuning.cohesionExponent < 0 || !(s.tuning.cohesionReferenceTimestep > 0))
    throw std::runtime_error("\"cohesion\" and \"cohesion_exponent\" must be >= 0, \"cohesion_reference_timestep\" > 0 in " + path.string());
  if (!(s.tuning.deformableSampling > 0)) throw std::runtime_error("\"deformable_sampling\" must be > 0 in " + path.string());
  if (s.tuning.groundFriction < 0) throw std::runtime_error("\"ground_friction\" must be >= 0 in " + path.string());

  // The basin model lives in its own asset file (its path relative to the scene file), or is
  // written inline as an object (saved runs and the fft_app scene).
  json basin = j.at("basin").is_object() ? j.at("basin") : readJson(directory / j.at("basin").get<std::string>());
  s.basinSource = basin;
  for (const auto& box : basin.at("solids")) s.solids.push_back({readVec3(box.at("min")), readVec3(box.at("max"))});
  // "drain": "plugged" closes the hole with the basin's plug box, so the pool keeps its
  // water when the fountain (the pump) is off.
  std::string drainMode = j.value("drain", std::string("open"));
  if (drainMode != "open" && drainMode != "plugged") throw std::runtime_error("\"drain\" must be \"open\" or \"plugged\"");
  if (drainMode == "plugged") {
    const json& plug = basin.at("drain_plug");
    s.solids.push_back({readVec3(plug.at("min")), readVec3(plug.at("max"))});
  } else if (basin.contains("drain")) {
    s.hasDrain = true;
    s.drain = {readVec3(basin["drain"].at("min")), readVec3(basin["drain"].at("max"))};
  }

  s.waterMin = readVec3(j.at("water_block").at("min"));
  s.waterMax = readVec3(j.at("water_block").at("max"));

  json f = j.value("fountain", json::object());
  s.fountain.enabled = f.value("enabled", s.fountain.enabled);
  if (f.contains("nozzle")) s.fountain.nozzle = readVec3(f["nozzle"]);
  if (f.contains("direction")) s.fountain.direction = readVec3(f["direction"]).normalized();
  s.fountain.speed = f.value("speed", s.fountain.speed);
  s.fountain.radius = f.value("radius", s.fountain.radius);
  s.fountain.halfWidth = f.value("half_width", s.fountain.halfWidth);
  s.lakeJetScale = j.value("lake_jet_scale", s.lakeJetScale);
  if (!(s.lakeJetScale > 0)) throw std::runtime_error("\"lake_jet_scale\" must be > 0 in " + path.string());
  s.lakeJetRing = j.value("lake_jet_ring", s.lakeJetRing);
  if (!(s.lakeJetRing >= .5 && s.lakeJetRing <= 1.5))
    throw std::runtime_error("\"lake_jet_ring\" must be in 0.5..1.5 in " + path.string());
  s.lakeJetRingSpeed = j.value("lake_jet_ring_speed", s.lakeJetRingSpeed);
  if (!(s.lakeJetRingSpeed >= .3 && s.lakeJetRingSpeed <= 1.5))
    throw std::runtime_error("\"lake_jet_ring_speed\" must be in 0.3..1.5 in " + path.string());

  // Optional breakup into spray and mist (FluidSolver::Spray; docs/USER_GUIDE.md, "Spray and mist").
  json spray = j.value("spray", json::object());
  s.spray.enabled = spray.value("enabled", false);
  s.spraySlots = spray.value("slots", s.spraySlots);
  s.spray.maxChildren = spray.value("max_children", s.spray.maxChildren);
  if (spray.contains("air_velocity")) s.spray.airVelocity = readVec3(spray["air_velocity"]);
  sprayFields(s.spray, [&](const char* key, double& value) { value = spray.value(key, value); });
  if (!(s.spray.surfaceTension >= 0 && s.spray.relaxTime > 0 && s.spray.minDiameter > 0 && s.spray.maxChildren >= 2))
    throw std::runtime_error("Invalid \"spray\" section in " + path.string());

  // Rigid spheres: mass from "density" (kg/m^3) unless "mass" is given.
  for (const auto& b : j.value("bodies", json::array())) {
    Body body;
    body.id = b.value("id", "body " + std::to_string(s.bodies.size() + 1));
    body.shape = b.value("shape", std::string("sphere"));
    body.radius = b.value("radius", body.radius);
    body.position = readVec3(b.at("position"));
    if (b.contains("velocity")) body.velocity = readVec3(b["velocity"]);
    body.mass = b.contains("mass") ? b["mass"].get<double>()
                                   : b.value("density", 500.0) * 4.0 / 3 * M_PI * std::pow(body.radius, 3);
    body.restitution = b.value("restitution", 0.0);
    body.friction = b.value("friction", body.friction);
    body.static_friction = b.value("static_friction", body.friction);
    Kinematic k;
    if (b.contains("kinematic")) {
      k.enabled = true;
      k.velocity = readVec3(b["kinematic"].at("velocity"));
      k.until = b["kinematic"].value("until", 1e9);
      body.fixed = true;  // not moved by gravity or the water
    }
    s.bodies.push_back(body);
    s.motion.push_back(k);
  }
  return s;
}

namespace {
json vec(const Vec3& v) { return {v.x(), v.y(), v.z()}; }
json box(const SolidBox& b) { return {{"min", vec(b.min)}, {"max", vec(b.max)}}; }
}  // namespace

json fluidSceneToJson(const FluidScene& s) {
  json solids = json::array();
  for (const SolidBox& b : s.solids) solids.push_back(box(b));
  json basin = {{"solids", solids}};
  if (s.hasDrain) basin["drain"] = box(s.drain);
  const auto& t = s.tuning;
  json j = {{"settings", {{"fps", s.fps}, {"timestep", s.timestep}, {"gravity", vec(s.gravity)}, {"ground_z", s.groundZ},
                          {"remove_water_beyond", s.removeWaterBeyond}}},
            {"material", {{"density", s.material.rest_density}, {"viscosity", s.material.viscosity},
                          {"smoothing_radius", s.material.smoothing_radius}, {"iterations", s.material.iterations}}},
            {"tuning", {{"epsilon", t.relaxation}, {"k", t.tensileStrength}, {"delta_q", t.tensileDistance},
                        {"n", t.tensileExponent}, {"body_coupling", t.bodyCoupling}, {"ground_friction", t.groundFriction},
                        {"deformable_sampling", t.deformableSampling}, {"cohesion", t.cohesion},
                        {"cohesion_exponent", t.cohesionExponent}, {"cohesion_reference_timestep", t.cohesionReferenceTimestep}}},
            {"basin", basin},  // inline, with the drain plug already among the solids if it was plugged
            {"drain", "open"},
            {"water_block", {{"min", vec(s.waterMin)}, {"max", vec(s.waterMax)}}},
            {"fountain", {{"enabled", s.fountain.enabled}, {"nozzle", vec(s.fountain.nozzle)},
                          {"direction", vec(s.fountain.direction)}, {"speed", s.fountain.speed}, {"radius", s.fountain.radius},
                          {"half_width", s.fountain.halfWidth}}}};
  if (s.lakeJetScale != 1) j["lake_jet_scale"] = s.lakeJetScale;
  if (s.lakeJetRing != 1) j["lake_jet_ring"] = s.lakeJetRing;
  if (s.lakeJetRingSpeed != 1) j["lake_jet_ring_speed"] = s.lakeJetRingSpeed;
  if (s.spray.enabled) {
    FluidSolver::Spray p = s.spray;
    json spray = {{"enabled", true}, {"slots", s.spraySlots}, {"max_children", p.maxChildren}, {"air_velocity", vec(p.airVelocity)}};
    sprayFields(p, [&](const char* key, double& value) { spray[key] = value; });
    j["spray"] = spray;
  }
  return j;
}
}
