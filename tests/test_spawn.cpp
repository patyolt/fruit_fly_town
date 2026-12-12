// Body::spawn_time: a body that appears later. Before its spawn time it does not fall, is not
// seen by flies, is not in the animation (radius 0) and has no soft mesh; from then on it moves
// exactly like the same body started at t = 0 in a second simulation shifted by the spawn time.
// Rigid sphere and box, a fly, soft fruit (the first one and one next to another), the round
// trip of the field, and a soft fruit appearing in water (its coupling starts at the spawn).
#include "check.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

using fft::Vec3;

namespace {
constexpr double kSpawn = 1;

const fft::Body& body(const fft::Simulation& sim, const std::string& id) {
  for (const auto& b : sim.world.bodies)
    if (b.id == id) return b;
  throw std::runtime_error("no body " + id);
}

fft::Scene base() {
  fft::Scene s;
  s.timestep = 1.0 / 120;
  fft::DeformableMaterial flesh;
  flesh.density = 800, flesh.youngs_modulus = 3e5;
  s.materials["flesh"] = flesh;
  return s;
}

fft::Body ball() {  // a rigid sphere thrown with spin
  fft::Body b;
  b.id = "ball", b.kind = "fruit", b.radius = .2, b.mass = 2;
  b.position = {0, 0, 2}, b.velocity = {1, .5, 2}, b.angular_velocity = {0, 3, 0};
  return b;
}
fft::Body crate() {  // a tumbling box
  fft::Body b;
  b.id = "crate", b.shape = "box", b.size = {.4, .3, .2}, b.mass = 5;
  b.position = {5, 0, 1.5}, b.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(.4, Vec3(1, 1, 0).normalized()));
  b.velocity = {-.5, 0, 1}, b.angular_velocity = {1, -2, .5};
  return b;
}
fft::Body plum(const std::string& id, Vec3 position) {  // a soft fruit
  fft::Body b;
  b.id = id, b.kind = "fruit", b.material = "flesh", b.radius = .3;
  b.position = position, b.velocity = {.5, 0, 0}, b.angular_velocity = {0, 0, 2};
  return b;
}
fft::Body fly(const std::string& id, Vec3 position, bool fixed = false) {
  fft::Body b;
  b.id = id, b.kind = "fly", b.radius = .05, b.mass = .05, b.position = position, b.fixed = fixed;
  return b;
}

fft::Scene later(fft::Scene s, const std::vector<std::string>& ids) {
  for (auto& b : s.bodies)
    for (const auto& id : ids)
      if (b.id == id) b.spawn_time = kSpawn;
  return s;
}

// Runs `late` (bodies `ids` appear at kSpawn) and `early` (the same from t = 0) and compares the
// bodies' poses and velocities step by step for `seconds` after the spawn; returns the largest
// difference (m, m/s). Before the spawn, the late bodies must keep their scene state.
double compare(const fft::Scene& early, const std::vector<std::string>& ids, const std::string& module, double seconds) {
  fft::Simulation a(later(early, ids), module), b(early, module);
  auto scenePosition = [&](const std::string& id) {
    for (const auto& x : early.bodies)
      if (x.id == id) return x.position;
    throw std::runtime_error("no body " + id);
  };
  long spawnSteps = std::lround(kSpawn / early.timestep);
  for (long k = 0; k < spawnSteps - 1; ++k) {
    a.step();
    for (const auto& id : ids) {
      const fft::Body& x = body(a, id);
      require(x.removed && x.position == scenePosition(id), "Before its spawn time a body must not exist or move");
    }
  }
  a.step();  // the step that reaches the spawn time: the bodies appear at its end
  double worst = 0;
  for (long k = 0; k <= std::lround(seconds / early.timestep); ++k) {
    for (const auto& id : ids) {
      const fft::Body &x = body(a, id), &y = body(b, id);
      require(!x.removed, "After its spawn time the body must exist");
      worst = std::max({worst, (x.position - y.position).norm(), (x.velocity - y.velocity).norm(),
                        (x.angular_velocity - y.angular_velocity).norm(), (x.rotation.coeffs() - y.rotation.coeffs()).norm(),
                        std::abs(x.radius - y.radius), std::abs(x.mass - y.mass)});
    }
    if (a.soft) {  // soft fruit: the meshes too
      for (const auto& f : a.soft->fruits) {
        const std::string& id = a.world.bodies[f.body].id;
        if (std::find(ids.begin(), ids.end(), id) == ids.end()) continue;  // not spawned late: not shifted
        for (const auto& g : b.soft->fruits)
          if (b.world.bodies[g.body].id == id)
            for (size_t v = 0; v < f.mesh.x.size(); ++v) worst = std::max(worst, (f.mesh.x[v] - g.mesh.x[v]).norm());
      }
    }
    a.step(), b.step();
  }
  return worst;
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);

  // 1. Rigid sphere and box: shifted trajectories, through the bounces on the ground.
  {
    fft::Scene s = base();
    s.bodies = {ball(), crate()};
    double d = compare(s, {"ball", "crate"}, "rigid", 3);
    std::printf("rigid sphere and box spawned at %.1f s: largest difference to the run started at 0: %.2e\n", kSpawn, d);
    require(d < 1e-9, "A spawned rigid body must move like the same body started at t = 0");
  }

  // 2. A fly (with a fixed fruit to go for): the same flight, shifted.
  {
    fft::Scene s = base();
    fft::Body target = ball();
    target.fixed = true, target.velocity.setZero(), target.angular_velocity.setZero(), target.position = {3, 0, 1};
    s.bodies = {fly("fly", {0, 0, 1}), target};
    double d = compare(s, {"fly"}, "fly", 3);
    std::printf("fly spawned at %.1f s: largest difference %.2e\n", kSpawn, d);
    require(d < 1e-9, "A spawned fly must fly like the same fly started at t = 0");
  }

  // 2b. Scene::fly_start_time: the fly waits in place (out of the simulation, but drawn:
  //     Body::waiting) and then flies exactly like a fly with that spawn time.
  {
    fft::Scene s = base();
    fft::Body target = ball();
    target.fixed = true, target.velocity.setZero(), target.angular_velocity.setZero(), target.position = {3, 0, 1};
    s.bodies = {fly("fly", {0, 0, 1}), target};
    fft::Scene held = s;
    held.fly_start_time = kSpawn;
    fft::Simulation a(held, "fly"), b(later(s, {"fly"}), "fly");
    double worst = 0;
    for (long k = 0; k < std::lround((kSpawn + 3) / s.timestep); ++k) {
      const fft::Body &x = body(a, "fly"), &y = body(b, "fly");
      bool before = k < std::lround(kSpawn / s.timestep);
      require(x.removed == before && x.waiting == before, "A fly waits (removed and waiting) exactly until fly_start_time");
      require(!before || x.position == Vec3(0, 0, 1), "A waiting fly must stay where it starts");
      worst = std::max({worst, (x.position - y.position).norm(), (x.velocity - y.velocity).norm()});
      a.step(), b.step();
    }
    std::printf("fly held until fly_start_time %.1f s: largest difference to a fly spawned then %.2e\n", kSpawn, worst);
    require(worst < 1e-9, "A fly released at fly_start_time must fly like a fly spawned at that time");
  }

  // 3. Soft fruit: the first soft fruit of the simulation, and one next to a soft fruit that
  //    exists from the start (far away: they do not touch).
  {
    fft::Scene s = base();
    s.bodies = {plum("plum", {0, 0, 1})};
    double alone = compare(s, {"plum"}, "deformable", 2);
    s.bodies.push_back(plum("other", {10, 0, .3}));
    fft::Scene late = later(s, {"plum"});
    fft::Simulation early(late, "deformable");
    require(early.soft && early.soft->fruits.size() == 1, "Before its spawn time a soft fruit has no mesh");
    double beside = compare(s, {"plum"}, "deformable", 2);
    std::printf("soft fruit spawned at %.1f s: largest difference %.2e (alone), %.2e (beside another)\n", kSpawn, alone, beside);
    require(alone < 1e-9 && beside < 1e-9, "A spawned soft fruit must move like the same fruit started at t = 0");
  }

  // 4. Unseen and undrawn before its spawn time: a fly right next to it does not see it, the
  //    animation draws it with radius 0 and without a soft mesh until the frame at its spawn time.
  {
    fft::Scene s = base();
    s.fps = 10, s.frames = 16;
    s.bodies = {plum("plum", {0, 0, .3}), fly("fly", {.8, 0, .3}, true)};
    s.bodies[0].velocity.setZero(), s.bodies[0].angular_velocity.setZero();
    s.bodies[0].spawn_time = kSpawn;
    fft::Simulation sim(s, "all");
    fft::FlyController eye;
    while (sim.time() < kSpawn - 1e-9) {
      require(eye.see(sim.world, body(sim, "fly")).empty(), "A fruit before its spawn time must be invisible to flies");
      sim.step();
    }
    require(eye.see(sim.world, body(sim, "fly")).size() == 1, "After its spawn time the fly must see the fruit");
    nlohmann::json animation = fft::simulate(s, "all", "");
    for (const auto& frame : animation["frames"]) {
      bool spawned = frame["time"].get<double>() >= kSpawn - 1e-9;
      double radius = frame["bodies"][0]["radius"].get<double>();
      bool mesh = frame.contains("soft") && !frame["soft"].empty();
      require(spawned ? radius == .3 && mesh : radius == 0 && !mesh, "Animation: the fruit appears in the frame of its spawn time");
    }
    // The field survives the round trip; bodies without it do not get it.
    fft::Scene back = fft::parseScene(fft::sceneToJson(s));
    require(back.bodies[0].spawn_time == kSpawn && back.bodies[1].spawn_time == 0, "spawn_time round trip");
    require(fft::sceneToJson(s)["bodies"][0].contains("spawn_time") && !fft::sceneToJson(s)["bodies"][1].contains("spawn_time"),
            "spawn_time is written only for bodies that have one");
  }

  // 5. In water (scenes/town_test.json): the plum appears at 0.25 s; only then is it coupled.
  {
    fft::Scene s = fft::loadScene(FFT_SOURCE_DIR "/scenes/town_test.json");
    s.water_on_gpu = false;
    for (auto& b : s.bodies)
      if (b.id == "plum") b.spawn_time = .25;
    fft::Simulation sim(s);
    require(sim.water->solver->deformableCount() == 1, "Before its spawn time the plum is not in the water");
    sim.advanceTo(.25);
    require(sim.water->solver->deformableCount() == 2 && sim.soft->fruits.size() == 2, "At its spawn time the plum enters the water");
    sim.advanceTo(.5);
    const fft::Body& plum = body(sim, "plum");
    std::printf("plum spawned into the town basin at 0.25 s: at 0.5 s z = %.3f m (from 1.3 m)\n", plum.position.z());
    require(plum.position.allFinite() && plum.position.z() < 1.3, "The spawned plum falls into the water");
  }
}
