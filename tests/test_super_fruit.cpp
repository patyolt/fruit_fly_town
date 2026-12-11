// Super fruit (Body::super): every fly sees it at any distance and goes for it, ignoring nearer
// normal fruit; the first fly to reach it eats it whole in that step and grows to
// super_fly_radius (mass with the volume). Not spawned yet or eaten: flies behave as before.
// Rigid and soft super fruit.
#include "check.hpp"
#include "fft/interactions/FruitInteraction.hpp"
#include "fft/model/Simulation.hpp"
#include <cmath>
#include <cstdio>
#include <string>

using fft::Vec3;

namespace {
fft::Body fly(const std::string& id, Vec3 position, const std::string& type = "thruster") {
  fft::Body b;
  b.id = id, b.kind = "fly", b.fly_type = type, b.radius = .05, b.mass = .05, b.position = position;
  return b;
}
fft::Body fruit(const std::string& id, Vec3 position, double radius, bool super = false) {
  fft::Body b;
  b.id = id, b.kind = "fruit", b.radius = radius, b.mass = 1000 * 4.18879 * radius * radius * radius;
  b.position = position, b.super = super;
  return b;
}
fft::Body& body(fft::Simulation& sim, const std::string& id) {
  for (auto& b : sim.world.bodies)
    if (b.id == id) return b;
  throw std::runtime_error("no body " + id);
}
bool inReach(const fft::Scene& s, const fft::Body& f, const fft::Body& fly) {
  return (f.position - fly.position).norm() <= f.radius + fly.radius + s.bite_distance;
}

// Flies the scene until the super fruit is eaten (or `seconds`); checks every step that it
// disappears exactly in the step in which a fly first reaches it. Returns the time it was eaten.
double untilEaten(fft::Simulation& sim, const std::string& super, double seconds) {
  while (sim.time() < seconds) {
    std::vector<fft::Body> before = sim.world.bodies;
    sim.step();
    const fft::Body& f = body(sim, super);
    bool reached = false;
    for (const auto& b : sim.world.bodies) reached |= b.kind == "fly" && inReach(sim.world, f, b);
    if (!f.removed) {
      require(!reached, "A super fruit must be eaten in the step a fly reaches it");
      continue;
    }
    // The eater: grown to super_fly_radius, mass scaled by the volume ratio; nobody else changed.
    int grown = 0;
    for (size_t i = 0; i < before.size(); ++i) {
      const fft::Body &was = before[i], &now = sim.world.bodies[i];
      if (now.kind != "fly" || now.radius == was.radius) continue;
      ++grown;
      double ratio = std::pow(sim.world.super_fly_radius / was.radius, 3);
      std::printf("  %s ate %s at %.2f s: radius %.2f -> %.2f m, mass %.3f -> %.3f kg (x %.0f, volume ratio %.0f)\n", now.id.c_str(),
                  super.c_str(), sim.time(), was.radius, now.radius, was.mass, now.mass, now.mass / was.mass, ratio);
      require(now.radius == sim.world.super_fly_radius && std::abs(now.mass / was.mass / ratio - 1) < 1e-12,
              "The eater grows to super_fly_radius, its mass with the volume");
      require(now.position.z() >= now.radius - 1e-9, "The grown fly must not start inside the ground");
    }
    require(grown == 1, "Exactly one fly eats the super fruit");
    return sim.time();
  }
  return -1;
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);

  // 1. A fly 60 m from a super fruit (vision range 8 m) flies there, ignoring a fruit 3 m away.
  for (std::string type : {"thruster", "drifter"}) {
    fft::Scene s;
    s.bodies = {fly("fly", {0, 0, 1}, type), fruit("apple", {-3, 0, .1}, .1), fruit("super", {60, 0, .5}, .5, true)};
    require(60 > s.fly_vision_range, "The super fruit must be beyond the vision range");
    fft::Simulation sim(s);
    double eaten = untilEaten(sim, "super", 120);
    std::printf("%s: ate the super fruit 60 m away after %.1f s; the apple 3 m away kept radius %.3f m\n", type.c_str(), eaten,
                body(sim, "apple").radius);
    require(eaten > 0, "The fly must reach the far super fruit");
    require(body(sim, "apple").radius == .1, "The nearer normal fruit must be ignored while the super fruit exists");
  }

  // 2. Not spawned yet: the fly goes for the normal fruit (and bites it).
  {
    fft::Scene s;
    s.bodies = {fly("fly", {0, 0, 1}), fruit("apple", {-3, 0, .1}, .1), fruit("super", {60, 0, .5}, .5, true)};
    s.bodies[2].spawn_time = 100;
    fft::Simulation sim(s);
    sim.advanceTo(10);
    std::printf("super fruit not spawned yet: the apple was bitten to %.3f m in 10 s\n", body(sim, "apple").radius);
    require(body(sim, "apple").radius < .1, "Without a spawned super fruit the fly goes for the normal fruit");
  }

  // 3. After it is eaten, flies return to normal fruit: a second fly heads for the super fruit
  //    (away from a pear 3 m behind it, within its vision range) and turns to the pear only
  //    after the first fly ate it.
  {
    fft::Scene s;
    s.bodies = {fly("fly", {2, 0, 1}), fly("second", {-4, 0, 1}), fruit("pear", {-7, 0, .1}, .1), fruit("super", {0, 0, .5}, .5, true)};
    fft::Simulation sim(s);
    double startGap = (body(sim, "second").position - body(sim, "pear").position).norm();
    double eaten = untilEaten(sim, "super", 20);
    double gap = (body(sim, "second").position - body(sim, "pear").position).norm();
    require(eaten > 0 && body(sim, "fly").radius == s.super_fly_radius, "The first fly eats the super fruit");
    require(gap > startGap && body(sim, "pear").radius == .1, "While the super fruit exists the second fly ignores the pear");
    sim.advanceTo(eaten + 10);
    std::printf("after the super fruit (eaten at %.2f s): second fly %.2f m from the pear (was %.2f m), pear bitten to %.3f m\n", eaten,
                gap, startGap, body(sim, "pear").radius);
    require(body(sim, "pear").radius < .1, "After the super fruit is eaten flies go for normal fruit again");
  }

  // 4. Several flies in reach in the same step: the nearest eats it.
  {
    fft::Scene s;
    s.bodies = {fruit("super", {0, 0, .5}, .5, true), fly("far", {.62, 0, .5}), fly("near", {0, .58, .5}), fly("big", {0, 0, 3})};
    s.bodies[3].radius = 3;  // already larger than super_fly_radius: would stay as it is
    fft::FruitInteraction{}.step(s, .01);
    require(s.bodies[0].removed && s.bodies[2].radius == s.super_fly_radius && s.bodies[1].radius == .05,
            "The nearest fly in reach eats the super fruit");
    require(std::abs(s.bodies[2].position.z() - s.super_fly_radius) < 1e-12, "The grown fly is lifted out of the ground");
  }

  // 5. A soft super fruit: seen from afar, eaten whole, its mesh leaves the FEM.
  {
    fft::Scene s;
    fft::DeformableMaterial flesh;
    flesh.density = 800, flesh.youngs_modulus = 3e5;
    s.materials["flesh"] = flesh;
    fft::Body soft = fruit("super", {30, 0, .5}, .5, true);
    soft.material = "flesh";
    s.bodies = {fly("fly", {0, 0, 1}, "drifter"), fruit("apple", {2, 0, .1}, .1), soft};
    fft::Simulation sim(s);
    require(sim.soft && sim.soft->fruits.size() == 1, "The soft super fruit has a mesh");
    double eaten = untilEaten(sim, "super", 60);
    std::printf("soft super fruit 30 m away eaten after %.1f s; soft meshes left: %zu\n", eaten, sim.soft->fruits.size());
    require(eaten > 0 && sim.soft->fruits.empty() && body(sim, "apple").radius == .1, "The soft super fruit is eaten whole");
  }
}
