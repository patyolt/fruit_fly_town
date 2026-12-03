#pragma once
#include "fft/model/Scene.hpp"
#include "fft/solvers/BondNetwork.hpp"
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
namespace fft {
// Rigid bodies (spheres and boxes) with gravity, contacts and friction. One step:
//  1. find all contacts (ground and the showcase terrain, sphere-sphere, sphere-box, box-box via BoxContact) and
//     start each from last step's impulses if it touched there too (warm starting),
//  2. add gravity, 3. sequential impulses with accumulated, clamped normal and friction
//  impulses (Catto), static or kinetic friction per contact, rolling resistance of spheres,
//  restitution above 1 cm/s,
//  4. split-impulse overlap removal, 5. symplectic Euler positions, 6. (Scene::sleeping)
//  islands that stayed still fall asleep. Pairs come from a sweep-and-prune broad phase.
// Bonded boxes (Scene::bond_strength, Body::bond_group) move as rigid clusters (BondNetwork).
// The solver remembers last step's contacts, so keep one solver per simulation and step it
// every time. Details and references: docs/RIGID_BODY.md.
class RigidBodySolver {
 public:
  void step(Scene& scene, double dt);
  void reset() { remembered.clear(), sleepStates.clear(), sleepIndex.clear(), bonds.reset(); }  // forget contacts, sleep states, bonds
  const BondNetwork& bondNetwork() const { return bonds; }  // mortar bonds (Scene::bond_strength)
  bool isAsleep(const std::string& id) const;  // is this body sleeping (Scene::sleeping)?

  // What one contact passes on to the next step.
  struct Memory {
    Vec3 localPoint;      // contact point in body b's frame (follows b when it moves)
    Vec3 normal;          // world normal, a -> b
    Vec3 tangentImpulse;  // friction impulse as a world vector
    Vec3 rollingImpulse;  // rolling-resistance angular impulse as a world vector
    double normalImpulse;
  };

 private:
  // Last step's contacts, by the ids of the two bodies ("" = ground).
  std::map<std::pair<std::string, std::string>, std::vector<Memory>> remembered;

  // Sleeping, per body (index; sleepIndex finds it by id): how long it has been still, and while asleep its island and the
  // state it fell asleep in (any change from outside wakes it).
  struct SleepState {
    double stillTime = 0;
    int island = -1;  // >= 0: asleep
    Vec3 position, size;
    Eigen::Quaterniond rotation;
    double radius = 0;
    std::string id;
  };
  std::vector<SleepState> sleepStates;
  std::unordered_map<std::string, int> sleepIndex;
  int nextIsland = 0;
  BondNetwork bonds;
  void wakeIsland(int island);
  void matchSleepStates(const Scene& s);
  // links: body index pairs that touched this step
  void updateSleep(Scene& s, const std::vector<std::pair<int, int>>& links, const std::vector<int>& island, double dt);
};
}
