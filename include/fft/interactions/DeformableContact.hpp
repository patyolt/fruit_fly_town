#pragma once
#include "fft/model/Body.hpp"
#include "fft/model/SolidBox.hpp"
#include <vector>
namespace fft {

// What a deformable body's vertices can touch: the ground plane, static axis-aligned boxes
// (basin walls, buildings) and rigid boxes and spheres (Body). DeformableSolver asks it for
// the obstacle a predicted vertex position lies in and turns every such contact into a
// velocity constraint of its implicit solve; the contact impulse it finds is handed back
// here, so rigid bodies receive the equal and opposite impulse (two-way coupling, with torque).
class DeformableContact {
 public:
  struct Hit {
    Vec3 normal = Vec3::UnitZ();  // outward surface normal of the obstacle
    double depth = 0;             // how far the point is inside, along normal (m)
    Vec3 surfaceVelocity = Vec3::Zero();
    int rigid = -1;               // index into the rigid bodies, -1 for the ground / static boxes
  };

  // verticalGuide: the rigid bodies slide on frictionless vertical guides (like a press
  // platen): they only take the vertical part of the contact impulses and do not turn; the
  // guide takes the rest. Without it, a board on a free ball is as unstable as a balance board.
  DeformableContact(double groundZ, const std::vector<SolidBox>& solids, std::vector<Body>& rigid,
                    bool verticalGuide = false);

  // The deepest obstacle containing the point (false if it is in none).
  bool find(const Vec3& point, Hit& hit) const;

  // The obstacle of `hit` pushed the vertex at `point` with `impulse` (N s): a rigid body
  // receives -impulse at that point. Sums the impulses on the deformable body as well.
  void react(const Hit& hit, const Vec3& point, const Vec3& impulse);

  Vec3 rigidImpulse() const { return fromRigid; }    // on the deformable, from rigid bodies (N s)
  Vec3 staticImpulse() const { return fromStatic; }  // from the ground and static boxes (N s)

 private:
  double groundZ;
  const std::vector<SolidBox>& solids;
  std::vector<Body>& rigid;
  bool guided;
  Vec3 fromRigid = Vec3::Zero(), fromStatic = Vec3::Zero();
};
}
