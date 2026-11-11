#pragma once
#include "fft/materials/FluidMaterial.hpp"
#include "fft/model/Scene.hpp"
#include <cstdint>
#include <unordered_map>
#include <vector>
namespace fft {

// A solid axis-aligned box the fluid cannot enter, e.g. the floor or a wall of the basin.
struct SolidBox {
  Vec3 min, max;
};

// Position Based Fluids (Macklin & Mueller 2013) on its own set of particles.
//
//  - Fluid particles: position, velocity, predicted position, lambda and density, one entry
//    per particle in each vector.
//  - Boundary particles: immovable particles sampled on the solid boxes. They count in the
//    density like water, so a particle next to a wall still sees a full neighbourhood.
//    A geometric constraint additionally keeps every particle out of the solids.
//  - Neighbours: a hash map from grid cell (size = kernel radius h) to the particles in it.
//  - Free surface: no constraint; artificial pressure (s_corr) prevents clustering.
//
// Units: m, kg, s. Each step has exactly the given length.
class FluidSolver {
 public:
  // PBF tuning parameters (paper symbols in brackets). Found by experiment for h = 0.1 m,
  // dt = 1/240 s, 4 iterations: a settling pool stays within ~3% of rest density and a
  // 2.5 m/s fountain jet reaches its ballistic height without particles being thrown out.
  // The paper's k = 0.1 is far too strong at this scale (the water explodes above ~0.003),
  // and a small epsilon lets sparse jets collapse into fast clusters.
  struct Tuning {
    double relaxation = 1500;       // [epsilon] softens the constraint where few neighbours exist
    double tensileStrength = 1e-4;  // [k] strength of the artificial pressure s_corr
    double tensileDistance = .2;    // [delta q] as a fraction of h
    int tensileExponent = 4;        // [n]
  };

  explicit FluidSolver(FluidMaterial material = {});

  // Scene setup
  void addParticle(const Vec3& position, const Vec3& velocity = Vec3::Zero());
  void setParticle(size_t i, const Vec3& position, const Vec3& velocity);
  void addSolid(const SolidBox& box);  // collision box + boundary particles on its surface
  void setGround(double z) { groundZ = z; }
  Tuning tuning;

  // One PBF step of exactly dt seconds.
  void step(double dt, const Vec3& gravity);

  // Coupling with the rigid-body Scene is not implemented yet: throws.
  void step(Scene& scene, double dt) const;

  // Read access
  size_t size() const { return position.size(); }
  const std::vector<Vec3>& positions() const { return position; }
  const std::vector<Vec3>& velocities() const { return velocity; }
  const std::vector<double>& densities() const { return density; }  // from the last step
  const std::vector<int>& neighboursOf(size_t i) const { return fluidNeighbours[i]; }
  const std::vector<Vec3>& boundaryParticles() const { return boundary; }
  const std::vector<SolidBox>& solids() const { return solidBoxes; }
  const FluidMaterial& materialUsed() const { return material; }
  double particleSpacing() const { return spacing; }  // rest distance between particles = h / 2
  double particleMass() const { return mass; }

 private:
  using CellKey = std::int64_t;
  using Grid = std::unordered_map<CellKey, std::vector<int>>;

  // SPH kernels (Mueller et al. 2003)
  double poly6(double r2) const;          // W(r), takes r^2
  Vec3 spikyGradient(const Vec3& d) const;  // grad W(d) with respect to the first particle
  double artificialPressure(double r2) const;

  // Spatial hash
  CellKey cellKey(const Vec3& p) const;
  void insert(Grid& grid, const Vec3& p, int index) const;
  template <class F>
  void forEachNearby(const Grid& grid, const Vec3& p, F visit) const;

  // Algorithm steps
  void findNeighbours();
  void computeLambdas();
  void computeCorrections();
  void applyViscosity();
  void keepOutOfSolids(Vec3& p) const;

  // Boundary setup
  void rebuildBoundary();
  bool insideAnySolid(const Vec3& p) const;
  bool nearOpenSpace(const Vec3& p) const;

  FluidMaterial material;
  double h;        // kernel radius
  double spacing;  // particle spacing at rest
  double mass;     // chosen so that a particle inside a full lattice has the rest density
  double poly6Factor, spikyFactor;
  double groundZ = -1e9;

  // One entry per fluid particle
  std::vector<Vec3> position, velocity, predicted, correction;
  std::vector<double> lambda, density;
  std::vector<std::vector<int>> fluidNeighbours, boundaryNeighbours;

  // Static geometry
  std::vector<SolidBox> solidBoxes;
  std::vector<Vec3> boundary;
  Grid boundaryGrid;
  Grid fluidGrid;  // rebuilt every step
};
}
