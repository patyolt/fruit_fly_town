// Fruit-seeking flies: a seeing filter (exact / noisy / invisible by distance), target choice,
// and two controllers (PID "drifter", flapping "thruster"). See docs/FLIES.md.
#include "fft/agents/FlyController.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace fft {
namespace {
constexpr double kEdibleRadius = .025;  // fruit this small is eaten up (FruitInteraction's floor)
constexpr double kGlance = .25;         // s between two noisy looks at distant fruit
constexpr double kSwitch = .75;         // go for another fruit only if it is nearer than 75 % of the current
// Stuck: further than kNear from the goal while its velocity, smoothed over kSmooth s (the
// thruster's up-and-down hops cancel out), stays below kSlow for kStuck s -> climb kClimb above
// the current height for kClimbTime s. Obstacles are not known to the fly; it only feels that
// it is pushing without getting anywhere.
constexpr double kNear = .3, kSlow = .25, kSmooth = .5, kStuck = .75, kClimb = 1, kClimbTime = 1.5;

constexpr double kWeightG = 9.81;  // m/s^2: thrust settings are multiples of the weight m * kWeightG

// Drifter: acceleration = kP e + kI (integral of e) + kD (v_fruit - v), with e = goal - position
// clamped to kErrorLimit. kP = w^2 and kD = 2 zeta w: natural frequency w = kOmega, damping
// ratio zeta = Scene::drifter_damping (1: no overshoot; 0.3: ~37 % overshoot). Far away P and D
// balance at the cruise speed kP kErrorLimit / kD = 0.6 w / zeta (4.4 m/s at zeta = 0.3): less
// damping = faster over long distances and more drift past the fruit.
constexpr double kOmega = 2.2, kI = .3, kErrorLimit = 1.2;
constexpr double kIntegralLimit = 1;  // m s, against wind-up while pushing against a wall

// Thruster: flaps (bursts of kFlap s at a force between the min and max thrust), at most one
// per flap interval, falling freely in between.
constexpr double kFlap = .05;   // s, length of one flap
constexpr double kCruise = 2;   // m/s, fastest planned speed

// Search (no fruit seen): the goal runs at kSearchSpeed along an outward (Archimedean) spiral
// around the point where the fly lost sight, kSpiralGap x fly_vision_range further out per loop
// (it sees that far to both sides, so the loops overlap and leave no gap), from kSearchStart to
// at most kSearchMax, at a height between kSearchLow and kSearchHigh; on top a random wander
// (Ornstein-Uhlenbeck: size kWander, changing over kWanderTime).
constexpr double kSearchSpeed = 2.5, kSpiralGap = .75, kSearchStart = .5, kSearchMax = 30;
constexpr double kSearchLow = .8, kSearchHigh = 2.5, kWander = .4, kWanderTime = 1;
constexpr double kPi = 3.14159265358979323846;

// FNV-1a hash of the fly's id: each fly gets its own, reproducible noise.
uint32_t seedOf(const std::string& id) {
  uint32_t h = 2166136261u;
  for (unsigned char c : id) h = (h ^ c) * 16777619u;
  return h;
}

// Hovering (cancelling gravity) comes first; the steering force gets what is left of the cap.
Vec3 hoverThenSteer(const Vec3& hover, Vec3 steer, double maxForce) {
  double left = maxForce - hover.norm();
  if (left <= 0) return hover * (maxForce / hover.norm());  // too heavy to hover: it sinks
  if (steer.norm() > left) steer *= left / steer.norm();
  return hover + steer;
}
}  // namespace

FlyController::Memory& FlyController::memoryOf(const Body& fly) {
  auto it = memory.find(fly.id);
  if (it == memory.end()) {
    it = memory.emplace(fly.id, Memory{}).first;
    it->second.random.seed(seedOf(fly.id));
    it->second.nextGlance = time;
  }
  return it->second;
}

std::vector<FlyController::Seen> FlyController::see(const Scene& s, const Body& fly) {
  Memory& m = memoryOf(fly);
  bool glance = time >= m.nextGlance - 1e-12;
  if (glance) m.nextGlance = time + kGlance;
  std::vector<Seen> seen;
  for (const Body& fruit : s.bodies) {
    if (fruit.kind != "fruit" || fruit.removed || !(fruit.radius > kEdibleRadius + 1e-9)) continue;
    if (fruit.super) {  // seen at any distance, exactly
      seen.push_back({fruit.id, fruit.position, fruit.radius, true, true});
      continue;
    }
    double distance = (fruit.position - fly.position).norm();
    if (distance > s.fly_vision_range) continue;  // too far: invisible
    if (distance <= s.fly_clear_range) {           // close: exact
      seen.push_back({fruit.id, fruit.position, fruit.radius, true});
      continue;
    }
    // In between: a noisy glimpse, standard deviation growing linearly with the distance beyond
    // the clear range, re-drawn every glance and held until the next one.
    if (glance || !m.glimpse.contains(fruit.id)) {
      std::normal_distribution<double> noise(0, s.fly_vision_noise * (distance - s.fly_clear_range));
      m.glimpse[fruit.id] = fruit.position + Vec3(noise(m.random), noise(m.random), noise(m.random));
    }
    seen.push_back({fruit.id, m.glimpse[fruit.id], fruit.radius, false});
  }
  return seen;
}

void FlyController::step(Scene& s, double dt) {
  for (Body& fly : s.bodies) {
    if (fly.kind != "fly" || fly.fixed || fly.removed) continue;  // removed: not spawned yet
    Memory& m = memoryOf(fly);
    std::vector<Seen> seen = see(s, fly);

    // Target: the nearest seen fruit, but keep the current one unless another is clearly nearer
    // (noisy glimpses would otherwise make it switch back and forth). A super fruit (the nearest,
    // if there are several) always wins.
    auto distance = [&](const Seen& f) { return (f.position - fly.position).norm(); };
    const Seen *current = nullptr, *nearest = nullptr, *super = nullptr;
    for (const Seen& f : seen) {
      if (f.id == m.target) current = &f;
      if (!nearest || distance(f) < distance(*nearest)) nearest = &f;
      if (f.super && (!super || distance(f) < distance(*super))) super = &f;
    }
    const Seen* target = current && !(nearest && distance(*nearest) < kSwitch * distance(*current)) ? current : nearest;
    if (super) target = super;
    std::string targetId = target ? target->id : "";
    if (targetId != m.target) m.integral.setZero(), m.stuckTime = 0;  // a new goal
    m.target = targetId;

    // Goal. A fruit: the point of its biting zone closest to the fly (at least 45 degrees above
    // it), so flies coming from different sides do not fight for one spot.
    Vec3 goal, goalVelocity = Vec3::Zero();
    if (target) {
      m.searching = false;
      Vec3 side = fly.position - target->position;
      side.z() = std::max(side.z(), side.head<2>().norm() + 1e-9);  // at least 45 degrees above the fruit
      goal = target->position + side.normalized() * (target->radius + fly.radius + s.bite_distance / 2);
      if (target->exact) {  // seen exactly twice in a row: its velocity is known too
        auto last = m.lastExact.find(target->id);
        if (last != m.lastExact.end()) goalVelocity = (target->position - last->second) / dt;
        m.lastExact[target->id] = target->position;
      }
    } else {
      // Nothing seen: search. The spiral is centred where it lost sight; each fly turns its own
      // (random) way and starts at its own angle.
      if (!m.searching) {
        m.searching = true;
        m.searchCenter = fly.position;
        m.searchCenter.z() = std::clamp(fly.position.z(), kSearchLow, kSearchHigh);
        m.searchAngle = 0;
        m.searchTurn = (m.random() & 1) ? 1 : -1;
        m.searchPhase = std::uniform_real_distribution<double>(0, 2 * kPi)(m.random);
        m.wander.setZero();
      }
      double perRadian = std::max(.5, kSpiralGap * s.fly_vision_range) / (2 * kPi);
      double r = std::min(kSearchMax, kSearchStart + perRadian * m.searchAngle);
      m.searchAngle += kSearchSpeed * dt / std::hypot(r, perRadian);  // constant speed along the spiral
      std::normal_distribution<double> unit(0, 1);
      double k = std::min(1., dt / kWanderTime);
      m.wander += -m.wander * k + kWander * std::sqrt(2 * k) * Vec3(unit(m.random), unit(m.random), .5 * unit(m.random));
      double a = m.searchPhase + m.searchTurn * m.searchAngle;
      goal = m.searchCenter + Vec3(r * std::cos(a), r * std::sin(a), 0) + m.wander;
      goal.z() = std::clamp(goal.z(), kSearchLow, kSearchHigh);
      goalVelocity = m.searchTurn * kSearchSpeed * Vec3(-std::sin(a), std::cos(a), 0);  // along the spiral
    }

    // Stuck (an obstacle in the way): climb straight up first, then try again.
    m.drift += (fly.velocity - m.drift) * std::min(1., dt / kSmooth);
    bool far = (goal - fly.position).norm() > kNear;
    m.stuckTime = far && m.drift.norm() < kSlow && time >= m.climbUntil ? m.stuckTime + dt : 0;
    if (m.stuckTime > kStuck) m.climbUntil = time + kClimbTime, m.climbGoal = fly.position + Vec3(0, 0, kClimb), m.stuckTime = 0;
    if (time < m.climbUntil) goal = m.climbGoal, goalVelocity.setZero();
    Vec3 hover = -fly.mass * s.gravity;

    Vec3 force;
    if (fly.fly_type == "drifter") {
      // PID on the position error (clamped: a cruise speed far away); the derivative acts on
      // the velocity difference to the fruit (no kick when a new glimpse moves the goal).
      Vec3 error = goal - fly.position;
      if (error.norm() > kErrorLimit) error *= kErrorLimit / error.norm();
      m.integral += error * dt;
      if (m.integral.norm() > kIntegralLimit) m.integral *= kIntegralLimit / m.integral.norm();
      double kP = kOmega * kOmega, kD = 2 * s.drifter_damping * kOmega;
      Vec3 acceleration = kP * error + kI * m.integral + kD * (goalVelocity - fly.velocity);
      force = hoverThenSteer(hover, fly.mass * acceleration, s.drifter_thrust * fly.mass * kWeightG);
    } else {
      // Thruster (flappy): a flap is a burst of kFlap s; a new one may start only
      // thruster_flap_interval s after the last. When it may, it plans a velocity towards the
      // goal that it can still brake from, v = v_fruit + min(cruise, sqrt(2 a d)), and the flap
      // that makes its average velocity over the coming interval T equal to that. During the
      // flap (length f) it accelerates at a = F/m + g, then falls freely for T - f, so it moves
      //   v T + a f (T - f/2) + g (T - f)^2 / 2,
      // which must equal v_plan T: F = m [(v_plan - v) T - g (T - f)^2 / 2] / (f (T - f/2)) - m g.
      // (Hovering from rest: 2.78 x its weight per default flap, net rise 0 over the interval.)
      // A flap weaker than the minimum thrust is not worth it: it waits (falls) and checks again
      // next step; a stronger one than the maximum is capped.
      double weight = fly.mass * kWeightG, interval = s.thruster_flap_interval;
      double flap = std::min(kFlap, interval / 2);
      if (m.beatStart < 0 || time >= m.beatStart + interval - 1e-9) {
        Vec3 toGoal = goal - fly.position;
        double d = toGoal.norm();
        double brake = std::max(.5, .5 * kWeightG * (s.thruster_max_thrust * flap / interval - 1));
        Vec3 planned = goalVelocity;
        if (d > 1e-9) planned += toGoal / d * std::min(kCruise, std::sqrt(2 * brake * d));
        Vec3 needed = fly.mass * (((planned - fly.velocity) * interval - s.gravity * ((interval - flap) * (interval - flap) / 2)) /
                                      (flap * (interval - flap / 2)) - s.gravity);
        double strength = needed.norm();
        if (strength >= s.thruster_min_thrust * weight) {
          m.thrustDirection = needed / strength;
          m.beatOn = std::min(strength, s.thruster_max_thrust * weight);  // flap force (N)
          m.beatStart = time;
        }
      }
      double on = m.beatStart < 0 ? 0 : std::clamp(m.beatStart + flap - time, 0., dt);  // flap time in this step
      force = m.thrustDirection * m.beatOn * (on / dt);
    }
    fly.velocity += force / fly.mass * dt;
  }
  time += dt;
}
}
