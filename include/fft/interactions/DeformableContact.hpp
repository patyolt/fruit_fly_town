#pragma once
#include "fft/model/Body.hpp"
#include "fft/model/ContactPlate.hpp"
#include "fft/model/SolidBox.hpp"
#include <vector>
namespace fft {

// What a deformable body's vertices can touch: the ground plane (and, with `terrain`, the
// showcase terrain's collision mesh, the surface the rigid bodies stand on), static axis-aligned boxes
// (basin walls, buildings), moving contact plates with prescribed motion, and rigid boxes and
// spheres (Body). The solvers ask it for the obstacle a predicted vertex position lies in:
// DeformableSolver turns every such contact into a velocity constraint of its implicit solve,
// TledSolver into a contact force (Heinstein et al. 2000). The contact impulse they find is
// handed back here, so rigid bodies receive the equal and opposite impulse (two-way coupling,
// with torque).
class DeformableContact {
 public:
  struct Hit {
    Vec3 normal = Vec3::UnitZ();  // outward surface normal of the obstacle
    double depth = 0;             // how far the point is inside, along normal (m)
    Vec3 surfaceVelocity = Vec3::Zero();
    int rigid = -1;               // index into the rigid bodies, -1 for the others
    int plate = -1;               // index into the plates, -1 for the others
  };

  // verticalGuide: the rigid bodies slide on frictionless vertical guides (like a press
  // platen): they only take the vertical part of the contact impulses and do not turn; the
  // guide takes the rest. Without it, a board on a free ball is as unstable as a balance board.
  // candidates: if given, only these rigid bodies (indices into `rigid`) are tested, e.g. those
  // whose bounding box overlaps the deformable body's (a broad phase; SoftFruits).
  DeformableContact(double groundZ, const std::vector<SolidBox>& solids, std::vector<Body>& rigid,
                    bool verticalGuide = false, const std::vector<ContactPlate>& plates = {},
                    const std::vector<int>* candidates = nullptr);

  // The deepest obstacle containing the point (false if it is in none).
  bool find(const Vec3& point, Hit& hit) const;

  // Effective mass of the obstacle of `hit` at `point` along the hit normal (kg): what a push
  // along the normal accelerates. Infinite for the ground, static boxes, plates and fixed bodies.
  double massAlongNormal(const Hit& hit, const Vec3& point) const;

  // The obstacle of `hit` pushed the vertex at `point` with `impulse` (N s): a rigid body
  // receives -impulse at that point. Sums the impulses on the deformable body as well.
  void react(const Hit& hit, const Vec3& point, const Vec3& impulse);

  Vec3 rigidImpulse() const { return fromRigid; }    // on the deformable, from rigid bodies (N s)
  Vec3 staticImpulse() const { return fromStatic; }  // from the ground and static boxes (N s)
  Vec3 plateImpulse() const { return fromPlates; }   // from the contact plates (N s)

  // The ground is also the showcase terrain (LakeTerrain::surfaceAt): a vertex below a triangle's
  // plane touches it along the triangle's normal, like the plane z = groundZ (Scene::lakeTerrain).
  bool terrain = false;

 private:
  double groundZ;
  const std::vector<SolidBox>& solids;
  std::vector<Body>& rigid;
  bool guided;
  std::vector<ContactPlate> plates;
  const std::vector<int>* candidates;
  Vec3 fromRigid = Vec3::Zero(), fromStatic = Vec3::Zero(), fromPlates = Vec3::Zero();
};
}
