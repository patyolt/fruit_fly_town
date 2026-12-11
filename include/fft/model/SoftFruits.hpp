#pragma once
#include "fft/model/DeformableBody.hpp"
#include "fft/model/Scene.hpp"
#include "fft/model/SolidBox.hpp"
#include <vector>
namespace fft {

// The soft fruits of a scene: every body of kind "fruit" whose material is DEFORMABLE becomes a
// tet-mesh ball (TetMesh::sphere(radius, fruit_mesh_refinement, fruit_mesh_layers)) stepped by
// the corotational implicit FEM (DeformableSolver). Its Body stays in the scene as a stand-in
// (Body::soft): the rigid solver skips it, flies see it, biting shrinks it, the animation shows
// it. Each step:
//   step():          one FEM step per fruit with its contacts (DeformableContact: ground, the
//                    static boxes given, and the scene's rigid bodies, two-way)
//   followBites():   a stand-in whose radius biting reduced scales its mesh down by the same
//                    factor (DeformableBody::scale); an eaten one (Body::removed) is dropped
//   updateStandIns(): stand-in position, velocity and mass from the mesh
// Two soft fruits do not touch each other (no deformable-deformable contact).
class SoftFruits {
 public:
  explicit SoftFruits(Scene& scene);  // every soft fruit not removed (add)
  // Body i becomes a soft fruit (if it is one: kind "fruit", DEFORMABLE material); false if not.
  // Also used for a fruit that appears later (Body::spawn_time, Simulation).
  bool add(Scene& scene, size_t i);

  struct Fruit {
    size_t body;           // index of the stand-in in Scene::bodies
    DeformableBody mesh;
    double radius;         // the stand-in radius the mesh was last scaled to
  };
  std::vector<Fruit> fruits;

  void step(Scene& scene, const std::vector<SolidBox>& obstacles, double dt);
  // Returns the indices (into `fruits`, before removal) of the fruits that were eaten.
  std::vector<size_t> followBites(Scene& scene);
  void updateStandIns(Scene& scene) const;
  std::vector<DeformableBody*> meshes();
  Vec3 lastContactImpulse = Vec3::Zero();  // N s, all fruits, last step (diagnostics)
};
}
