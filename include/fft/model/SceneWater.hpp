#pragma once
#include "fft/model/FountainEmitter.hpp"
#include "fft/model/Scene.hpp"
#include "fft/model/SoftFruits.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <memory>
#include <vector>
namespace fft {

// The water of an fft_app scene (Scene::water): the basin, the water block, the fountain pump
// and PBF (FluidSolver), coupled two-way with the soft fruits and with the rigid bodies near
// the water. Which rigid bodies take part is decided every step like a broad phase: those whose
// bounding box overlaps the water region (the basin's box grown by one kernel radius, reaching
// up to 2 m above the basin for the jet; on the showcase terrain, only where there is water and
// no higher than 1 m above its surface), at most pbf::kMaxBodies, nearest first; flies, the
// basin's own boxes, eaten fruit and soft-fruit stand-ins never. When that set changes, the
// solver's bodies are replaced (FluidSolver::clearRigidBodies + addBody) before the step.
// Within the step, a water particle only tests the bodies whose surface particles are among
// its neighbours, so far-away bodies cost nothing.
class SceneWater {
 public:
  SceneWater(const Scene& scene, SoftFruits* fruits);

  // One coupled step after the rigid bodies and the soft fruits have moved: the fountain pumps,
  // then the water and the coupled bodies correct each other.
  void step(Scene& scene, SoftFruits* fruits, double dt);
  void removeFruit(size_t index) { solver->removeDeformable(index); }  // an eaten soft fruit
  void addFruit(const DeformableBody& mesh) { solver->addDeformable(mesh); }  // a soft fruit that appeared
  void scaleFruit(size_t index, double factor) { solver->scaleDeformable(index, factor); }

  FluidScene setup;  // the scene's water section as the solver was built from it
  std::unique_ptr<FluidSolver> solver;
  std::unique_ptr<FountainEmitter> fountain;
  std::vector<size_t> coupled;  // indices into Scene::bodies of the bodies coupled in the last step
  std::vector<double> coupledSize;  // their radius (box: diagonal) when they were added
  SolidBox region;              // where bodies get coupled

  // The basin's boxes as fixed rigid boxes (kind "basin", ids "basin 1", ...): added to the
  // scene's bodies by Simulation, so rigid bodies and soft fruit land on the walls too.
  static std::vector<Body> basinBodies(const FluidScene& water);

 private:
  std::vector<FountainEmitter> inlets;
  size_t nextInlet = 0;
  double drainCredit = 0;  // particles the lakebed intake may still take (steady sink)
  // The showcase: the water level on a 1 m grid over the terrain, -infinity on dry land (grown
  // by 3 m), so the towers and other bodies on dry land never couple.
  std::vector<float> wetLevel;
  bool couplable(const Body& b) const;
};
}
