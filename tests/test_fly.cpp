#include "check.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/model/Simulation.hpp"
#include <cmath>
#include <string>

namespace {
fft::Body makeFly(const std::string& id, const std::string& type, fft::Vec3 position) {
  fft::Body fly;
  fly.id = id;
  fly.kind = "fly";
  fly.fly_type = type;
  fly.radius = type == "drifter" ? .06 : .05;
  fly.mass = type == "drifter" ? .12 : .05;
  fly.position = position;
  return fly;
}
fft::Body makeFruit(const std::string& id, fft::Vec3 position) {
  fft::Body fruit;
  fruit.id = id;
  fruit.kind = "fruit";
  fruit.radius = .15;
  fruit.mass = 1.5;
  fruit.position = position;
  return fruit;
}
// Smallest gap between a fly and a fruit surface over a run.
double closestGap(fft::Simulation& sim, const std::string& fly, const std::string& fruit, double seconds) {
  double best = 1e300;
  while (sim.time() < seconds) {
    sim.step();
    const fft::Body *a = nullptr, *b = nullptr;
    for (const auto& body : sim.world.bodies) {
      if (body.id == fly) a = &body;
      if (body.id == fruit) b = &body;
    }
    best = std::min(best, (a->position - b->position).norm() - a->radius - b->radius);
  }
  return best;
}
}  // namespace

int main() {
  // 1. Thrust caps (multiples of the weight m * 9.81 N): one controller step changes the velocity
  //    by at most drifter_thrust * 9.81 * dt (drifter) or thruster_max_thrust * 9.81 * dt (thruster).
  for (std::string type : {"thruster", "drifter"}) {
    fft::Scene s;
    s.bodies = {makeFly("fly", type, {0, 0, 1}), makeFruit("fruit", {3, 0, 1})};
    fft::FlyController flies;
    flies.step(s, .01);
    double dv = s.bodies[0].velocity.norm(), cap = type == "drifter" ? s.drifter_thrust : s.thruster_max_thrust;
    require(dv > 0 && dv <= cap * 9.81 * .01 + 1e-12, std::string("Fly thrust cap exceeded (" + type + ")").c_str());
  }

  // 1b. Thruster flaps: a new flap starts at least thruster_flap_interval after the previous one,
  //     and a flap's force lies between the minimum and maximum thrust. Measured only in free
  //     flight: hovering at the fruit, its hops touch the fruit, and a contact push is no flap. The
  //     first flap seen after a contact may have begun during it, so intervals are only measured
  //     from the second one on.
  {
    fft::Scene air;
    air.thruster_flap_interval = .3;
    air.bodies = {makeFly("fly", "thruster", {0, 0, 2}), makeFruit("fruit", {4, 0, .15})};
    fft::Simulation sim(air);
    const double dt = air.timestep, weight = 9.81;
    double lastStart = -1, minGap = 1e9, peak = 0, weakestPeak = 1e9, strongest = 0;
    bool thrusting = false;
    int since = 0;  // flap starts since the last contact
    for (int i = 0; i < int(4 / dt); ++i) {
      fft::Vec3 before = sim.world.bodies[0].velocity;
      sim.step();
      const fft::Body &fly = sim.world.bodies[0], &fruit = sim.world.bodies[1];
      bool touching = (fly.position - fruit.position).norm() - fly.radius - fruit.radius < 1e-3 || fly.position.z() - fly.radius < 1e-3;
      if (touching) {
        thrusting = false, since = 0;
        continue;
      }
      double thrust = ((fly.velocity - before) / dt - air.gravity).norm() / weight;  // in free flight: thrust only
      bool now = thrust > 1e-6;
      if (now && !thrusting) {  // a flap starts
        if (since >= 2) minGap = std::min(minGap, sim.time() - lastStart), weakestPeak = std::min(weakestPeak, peak);
        lastStart = sim.time(), peak = 0, ++since;
      }
      if (now) peak = std::max(peak, thrust), strongest = std::max(strongest, thrust);
      thrusting = now;
    }
    require(minGap < 1e9 && minGap >= air.thruster_flap_interval - 1e-9, "Thruster flaps closer than the flap interval");
    require(strongest <= air.thruster_max_thrust + 1e-9 && weakestPeak >= air.thruster_min_thrust - 1e-9,
            "Thruster flap force outside [min, max] thrust");
  }

  // 2. Seeing filter: beyond the vision range invisible, within the clear range exact, in
  //    between noisy with standard deviation fly_vision_noise * (distance - clear range).
  fft::Scene s;
  s.gravity.setZero();
  s.bodies = {makeFly("fly", "thruster", {0, 0, 0}), makeFruit("near", {.5, 0, 0})};
  fft::FlyController eyes;
  auto seen = eyes.see(s, s.bodies[0]);
  require(seen.size() == 1 && seen[0].exact && (seen[0].position - s.bodies[1].position).norm() == 0, "Near fruit must be exact");
  s.bodies[1].position = {9, 0, 0};
  require(eyes.see(s, s.bodies[0]).empty(), "Fruit beyond the vision range must be invisible");
  s.bodies[1].position = {5, 0, 0};
  double sum = 0, sum2 = 0;
  const int glances = 2000;
  for (int i = 0; i < glances; ++i) {
    eyes.step(s, .25);  // one glance per call
    s.bodies[0].position.setZero(), s.bodies[0].velocity.setZero();
    double error = eyes.see(s, s.bodies[0])[0].position.x() - 5;
    sum += error, sum2 += error * error;
  }
  double sigma = std::sqrt(sum2 / glances - (sum / glances) * (sum / glances)), expected = s.fly_vision_noise * (5 - s.fly_clear_range);
  require(near(sigma, expected, .1 * expected) && std::abs(sum / glances) < .1, "Vision noise must grow with distance");

  // 3. Both fly types reach biting reach of a fruit 5 m away and it shrinks; nothing in sight:
  //    they hover where they are.
  for (std::string type : {"thruster", "drifter"}) {
    fft::Scene field;
    field.enable_biting = true;
    field.bodies = {makeFly("fly", type, {-5, 0, 1.5}), makeFruit("fruit", {0, 0, .15 - 1e-4})};
    fft::Simulation sim(field);
    require(closestGap(sim, "fly", "fruit", 8) <= field.bite_distance, std::string("Fly must reach the fruit (" + type + ")").c_str());
    require(sim.world.bodies[1].radius < .15, std::string("Fly must bite the fruit (" + type + ")").c_str());
    while (!sim.world.bodies[1].removed && sim.time() < 15) sim.step();  // eaten: removed and frozen
    fft::Vec3 eatenAt = sim.world.bodies[1].position;
    for (int i = 0; i < 240; ++i) sim.step();
    require(sim.world.bodies[1].removed && sim.world.bodies[1].position == eatenAt, std::string("Eaten fruit must be removed (" + type + ")").c_str());

    // Nothing in sight: it searches (outward spiral) and finds a fruit 11 m away, beyond its
    // 8 m vision range, flying between 0.5 and 3 m high.
    fft::Scene empty;
    empty.enable_biting = true;
    empty.bodies = {makeFly("fly", type, {0, 0, 1.5}), makeFruit("far", {11, 0, .15 - 1e-4})};
    fft::Simulation search(empty);
    double low = 1e9, high = -1e9;
    while (search.world.bodies[1].radius >= .15 && search.time() < 25) {
      search.step();
      low = std::min(low, search.world.bodies[0].position.z()), high = std::max(high, search.world.bodies[0].position.z());
    }
    require(search.world.bodies[1].radius < .15, std::string("A searching fly must find a fruit beyond its sight (" + type + ")").c_str());
    require(low > .1 && high < 3, std::string("A searching fly must stay at search height (" + type + ")").c_str());
  }

  // 3b. Drifter damping: with drifter_damping 0.3 it overshoots its fruit clearly more than with
  //     1 (critically damped). Exact vision (clear range 10 m) so only the controller matters.
  auto overshoot = [](double damping) {
    fft::Scene sc;
    sc.drifter_damping = damping;
    sc.fly_vision_range = 12, sc.fly_clear_range = 10;
    sc.bodies = {makeFly("fly", "drifter", {-4, 0, .5}), makeFruit("fruit", {0, 0, .15 - 1e-4})};
    fft::Simulation sim(sc);
    double furthest = -1e9;
    while (sim.time() < 4) sim.step(), furthest = std::max(furthest, sim.world.bodies[0].position.x());
    return furthest;  // the goal is on the near side of the fruit (x < 0): x > 0 is past the fruit
  };
  require(overshoot(.3) > overshoot(1) + .2, "Lower drifter damping must drift further past the fruit");

  // 4. A fixed wall 1.2 m high between a thruster and its fruit: it gets stuck, climbs over and bites.
  fft::Scene walled;
  walled.enable_biting = true;
  fft::Body wall;
  wall.id = "wall";
  wall.shape = "box";
  wall.size = {.2, 3, 1.2};
  wall.position = {-2, 0, .6};
  wall.fixed = true;
  walled.bodies = {makeFly("fly", "thruster", {-5, 0, .6}), makeFruit("fruit", {0, 0, .15 - 1e-4}), wall};
  fft::Simulation over(walled);
  require(closestGap(over, "fly", "fruit", 12) <= walled.bite_distance, "A fly must climb over a wall to its fruit");
}
