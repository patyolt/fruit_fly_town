#pragma once
#include "fft/model/Scene.hpp"
#include <map>
#include <random>
#include <string>
#include <vector>
namespace fft {
// Steers every fly (Body::kind == "fly") toward fruit. Per fly, every step:
//  1. seeing filter: which fruit the fly sees and where (exact close up, noisy further away,
//     not at all beyond the vision range; see see()),
//  2. target: a super fruit (Body::super) whenever one is seen, else
//     the nearest seen fruit (kept unless another is clearly nearer), aiming at a point
//     inside biting reach; nothing seen: search in an outward spiral with a random wander; stuck
//     (far from the goal but hardly moving: an obstacle in the way): climb 1 m, then try again,
//  3. controller (Body::fly_type):
//     "drifter":  continuous force (up to drifter_thrust x its weight) from a PID controller on
//                 the position error; drifter_damping sets how far it drifts past its goal,
//     "thruster": flaps: short bursts between thruster_min_thrust and thruster_max_thrust x its
//                 weight, at most one per thruster_flap_interval, falling freely in between.
// The force is applied as a velocity change; the rigid solver then adds gravity and contacts.
// Theory and parameters: docs/FLIES.md.
class FlyController {
 public:
  void step(Scene& scene, double dt);

  // What a fly perceives of one fruit.
  struct Seen {
    std::string id;
    Vec3 position;
    double radius;
    bool exact;  // within the clear range: true position, updated every step
    bool super = false;  // a super fruit (Body::super)
  };
  // The seeing filter of fly `fly`: every fruit (kind "fruit", not eaten) within
  // fly_vision_range; within fly_clear_range its true position, beyond it a noisy position
  // (standard deviation fly_vision_noise per metre beyond the clear range) that is re-drawn
  // only every glance (kGlance s) and held in between. A super fruit: always, exactly.
  std::vector<Seen> see(const Scene& scene, const Body& fly);

 private:
  struct Memory {
    std::mt19937 random;                         // seeded from the fly's id: reproducible
    double nextGlance = 0;                       // time of the next noisy look
    std::map<std::string, Vec3> glimpse;         // fruit id -> last noisy position
    std::map<std::string, Vec3> lastExact;       // fruit id -> last exact position (velocity estimate)
    std::string target;                          // id of the fruit it is going for
    bool searching = false;                      // nothing seen: spiral search around searchCenter
    Vec3 searchCenter = Vec3::Zero(), wander = Vec3::Zero();
    double searchAngle = 0, searchPhase = 0, searchTurn = 1;
    Vec3 drift = Vec3::Zero();                   // smoothed velocity (hops cancel out)
    double stuckTime = 0;                        // how long it has been stuck
    double climbUntil = -1;                      // climbing over an obstacle until this time,
    Vec3 climbGoal = Vec3::Zero();               // straight up from where it got stuck
    Vec3 integral = Vec3::Zero();                // drifter: integral of the position error
    double beatStart = -1, beatOn = 0;           // thruster: start and force (N) of the last flap
    Vec3 thrustDirection = Vec3::Zero();
  };
  std::map<std::string, Memory> memory;  // per fly id
  double time = 0;
  Memory& memoryOf(const Body& fly);
};
}
