#pragma once
#include "fft/model/Scene.hpp"
#include <map>
#include <string>
#include <utility>
#include <vector>
namespace fft {
// Rigid bodies (spheres and boxes) with gravity, contacts and friction. One step:
//  1. find all contacts (ground, sphere-sphere, sphere-box, box-box via BoxContact) and
//     start each from last step's impulses if it touched there too (warm starting),
//  2. add gravity, 3. sequential impulses with accumulated, clamped normal and friction
//  impulses (Catto), static or kinetic friction per contact, rolling resistance of spheres,
//  restitution above 1 cm/s,
//  4. split-impulse overlap removal, 5. symplectic Euler positions.
// The solver remembers last step's contacts, so keep one solver per simulation and step it
// every time. Details and references: docs/RIGID_BODY.md.
class RigidBodySolver {
 public:
  void step(Scene& scene, double dt);
  void reset() { remembered.clear(); }  // forget last step's contacts (e.g. after editing)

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
};
}
