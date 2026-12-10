// Village buildings on the four-rivers terrain with a half-size lake: their level pads, a foot
// bridge on the banks of the north-east river, a road, the boulders kept clear of both, fruit on
// the sills, and the round trip of a saved run. Terrain options and pads are process-wide and
// frozen at first use, hence a test program of its own.
#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/model/Simulation.hpp"
#include "fft/model/Village.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>

using namespace fft;
using json = nlohmann::json;

namespace {
// The north-east river's centre line at t (LakeTerrain: direction (0.64, 0.768), bend
// 1.5 sin((t - 42) 0.075)) and the yaw (deg) of a span across it.
constexpr double ux = .64, uy = .7683749084919419;
Vec3 riverCentre(double t) {
  double bend = 1.5 * std::sin((t - 42) * .075);
  return {t * ux - bend * uy, t * uy + bend * ux, 0};
}
double acrossYaw(double t) {
  double slope = .1125 * std::cos((t - 42) * .075);
  return std::atan2(ux - slope * uy, -(uy + slope * ux)) * 180 / 3.14159265358979323846;
}

// Heights of the collision mesh's vertices inside a rectangle (centre, yaw, half sizes).
void heightRange(double x, double y, double yaw, double hx, double hy, double& lo, double& hi) {
  lo = 1e9, hi = -1e9;
  const auto& z = LakeTerrain::heights();
  double c = std::cos(yaw), s = std::sin(yaw);
  for (int j = 0; j < LakeTerrain::width; ++j)
    for (int i = 0; i < LakeTerrain::width; ++i) {
      double px = i * LakeTerrain::cell - LakeTerrain::radius - x, py = j * LakeTerrain::cell - LakeTerrain::radius - y;
      if (std::abs(px) > hx + hy || std::abs(py) > hx + hy) continue;
      if (std::abs(px * c + py * s) > hx || std::abs(py * c - px * s) > hy) continue;
      lo = std::min(lo, double(z[j * LakeTerrain::width + i])), hi = std::max(hi, double(z[j * LakeTerrain::width + i]));
    }
}
}  // namespace

int main() {
  const double bridgeT = 24;
  Vec3 bridge = riverCentre(bridgeT);
  json village = json::array();
  village.push_back({{"kind", "crow_step_cottage"}, {"variant", 1}, {"position", {30, 0}}, {"yaw_degrees", 90}, {"fruit", 1}});
  village.push_back({{"kind", "crow_step_cottage"}, {"variant", 2}, {"position", {48, 28}}, {"yaw_degrees", 250}, {"fruit", 1}});
  village.push_back({{"kind", "foot_bridge"}, {"position", {bridge.x(), bridge.y()}}, {"yaw_degrees", acrossYaw(bridgeT)},
                     {"parameter", 11}});
  village.push_back({{"kind", "lamp_post"}, {"position", {25, 4}}});
  json j = {{"schema_version", 1},
            {"terrain", "four_rivers_v1"},
            {"terrain_options", {{"lake_scale", .5}}},
            {"settings",
             {{"timestep", 1. / 90}, {"rigid_substeps", 3}, {"solver_iterations", 10}, {"bond_strength", 1e4}, {"sleeping", true},
              {"enable_fly", false}, {"enable_biting", false}, {"ground_z", -12}}},
            {"bodies", json::array()},
            {"village", village},
            {"roads", {{{"points", {{25.5, 0}, {24, 8}, {21.75, 13.3}}}, {"width", 3.5}}}}};
  Scene scene = parseScene(j);
  const auto& pads = LakeTerrain::pads();
  require(pads.size() == 5, "A pad per building and prop, two for the bridge");

  // Level pads: each house's footprint within 2 cm, no wet cell on any pad.
  for (size_t k = 0; k < pads.size(); ++k) {
    const auto& pad = pads[k];
    require(pad.level, "Every pad is level");
    double lo, hi;
    heightRange(pad.x, pad.y, pad.yaw, pad.halfX, pad.halfY, lo, hi);
    std::printf("pad %zu at (%.1f, %.1f): z %.3f, footprint heights %.4f..%.4f\n", k, pad.x, pad.y, pad.z, lo, hi);
    require(hi - lo < .02, "A pad's height range is below 2 cm");
    for (double u = -pad.halfX; u <= pad.halfX; u += .25)
      for (double v = -pad.halfY; v <= pad.halfY; v += .25) {
        auto s = LakeTerrain::sample(pad.x + u * std::cos(pad.yaw) - v * std::sin(pad.yaw),
                                     pad.y + u * std::sin(pad.yaw) + v * std::cos(pad.yaw));
        require(s.surface == s.bed, "No pad cell is wet");
      }
  }
  require(pads[2].z == pads[3].z, "The bridge's abutments share one height");

  // The bridge: deck clear of the water, girders clear of the ground between the abutments.
  double water = LakeTerrain::sample(bridge.x(), bridge.y()).surface, deck = 1e9, clearance = 1e9;
  require(water > LakeTerrain::sample(bridge.x(), bridge.y()).bed, "The bridge spans the river");
  for (const Body& b : scene.bodies) {
    if (b.bond_group != "prop2" || b.size.x() < 8) continue;  // the girders
    Vec3 lo, hi;
    b.bounds(lo, hi);
    deck = std::min(deck, lo.z());
    Vec3 axis = b.rotation * Vec3::UnitX();
    for (double s = -b.size.x() / 2; s <= b.size.x() / 2; s += .1) {
      Vec3 p = b.position + s * axis, n;
      clearance = std::min(clearance, lo.z() - LakeTerrain::surfaceAt(p.x(), p.y(), n));
    }
  }
  std::printf("bridge: river surface %.3f, girders' underside %.3f, least clearance over the ground %.3f\n", water, deck,
              clearance);
  require(deck - water > .5, "The bridge's girders clear the river by more than 0.5 m");
  require(clearance > -1e-3, "The girders do not cut into the ground");

  // Boulders: still 100, none on a pad or road or within 2 m of them.
  const auto& rocks = LakeTerrain::rocks();
  require(rocks.size() == 100, "Still 100 boulders");
  for (const auto& rock : rocks) {
    for (const auto& pad : pads) {
      double dx = rock.x - pad.x, dy = rock.y - pad.y, c = std::cos(pad.yaw), s = std::sin(pad.yaw);
      double u = std::max(0., std::abs(dx * c + dy * s) - pad.halfX), v = std::max(0., std::abs(dy * c - dx * s) - pad.halfY);
      require(std::hypot(u, v) > 2 + rock.a - 1e-9, "No boulder within 2 m of a pad");
    }
    for (const auto& road : scene.roads)
      for (size_t k = 0; k + 1 < road.points.size(); ++k) {
        Vec3 a(road.points[k][0], road.points[k][1], 0), b(road.points[k + 1][0], road.points[k + 1][1], 0), p(rock.x, rock.y, 0);
        double t = std::clamp((p - a).dot(b - a) / (b - a).squaredNorm(), 0., 1.);
        require((p - a - t * (b - a)).norm() > road.width / 2 + 2 + rock.a - 1e-9, "No boulder within 2 m of a road");
      }
  }

  // Round trip: a saved run keeps the roads and the pads, and loads again in this process.
  json saved = sceneToJson(scene);
  require(saved["roads"].size() == 1 && saved["roads"][0]["points"].size() == 3, "Roads round trip");
  require(saved["terrain_options"]["pads"].size() == pads.size(), "Pads round trip");
  Scene again = parseScene(saved);
  require(again.bodies.size() == scene.bodies.size() && again.roads.size() == 1, "A saved village scene loads again");

  // Fruit on the sills; everything stands still and sleeps on the terrain for 2 s.
  int fruit = 0;
  for (const Body& b : scene.bodies) fruit += b.id.rfind("fruit-house", 0) == 0;
  require(fruit == 2, "One fruit per cottage");
  Simulation sim(scene, "rigid");
  std::vector<Vec3> start;
  for (const Body& b : sim.world.bodies) start.push_back(b.position);
  sim.advanceTo(2);
  double moved = 0, fruitMoved = 0;
  std::string mover;
  int awake = 0;
  for (size_t i = 0; i < sim.world.bodies.size(); ++i) {
    const Body& b = sim.world.bodies[i];
    double m = (b.position - start[i]).norm();
    if (b.kind == "fruit") fruitMoved = std::max(fruitMoved, m);
    else if (m > moved) moved = m, mover = b.id;
    if (!b.fixed && !sim.rigidSolver.isAsleep(b.id)) ++awake;
  }
  std::printf("after 2 s: parts moved at most %.2e m (%s), fruit %.2e m, %d bodies awake\n", moved, mover.c_str(), fruitMoved,
              awake);
  require(moved < 2e-3, "The buildings stand still on their pads");
  require(fruitMoved < .02, "The fruit rests on its sill");
  require(awake == 0, "Everything sleeps after 2 s");
  return 0;
}
