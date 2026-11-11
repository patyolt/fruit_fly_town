#pragma once
#include "fft/materials/FluidMaterial.hpp"
#include "fft/model/Scene.hpp"
#include "fft/solvers/FluidKernels.hpp"
#include <memory>
#include <vector>
namespace fft {
class FluidGpu;

// A solid axis-aligned box the fluid cannot enter, e.g. the floor or a wall of the basin.
struct SolidBox {
  Vec3 min, max;
};

// Position Based Fluids (Macklin & Mueller 2013) on its own set of particles.
//
//  - Every step runs the phases in FluidKernels.hpp, one particle per thread, Jacobi style:
//    gravity, predict, cell keys, grid, neighbours, densities and lambda, corrections,
//    basin collisions, velocities, viscosity. The same code runs on the CPU (OpenMP) and,
//    when built with CUDA, on the GPU.
//  - Neighbours: cells of size h hashed into buckets; particle indices are sorted by bucket
//    and each bucket stores where its range starts and ends (GPU-friendly, no hash map).
//    Neighbour lists are built once per step and reused in every iteration; distances,
//    densities and gradients are recomputed from the updated positions.
//  - Walls: immovable particles sampled inside the solid boxes count in the density; a
//    geometric constraint keeps water out of the solids. The free surface is unconstrained.
//  - Drain: a particle that enters the drain region is parked (kept, but not simulated or
//    shown) until respawn() puts it back, so the number of particles never changes.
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
  enum class Device { Cpu, Gpu };

  explicit FluidSolver(FluidMaterial material = {}, Device device = Device::Cpu);
  ~FluidSolver();
  FluidSolver(const FluidSolver&) = delete;
  FluidSolver& operator=(const FluidSolver&) = delete;

  static bool gpuAvailable();  // built with CUDA and a CUDA device is present
  Device device() const { return onDevice; }

  // Scene setup
  void addParticle(const Vec3& position, const Vec3& velocity = Vec3::Zero());
  void addSolid(const SolidBox& box);  // collision box + wall particles inside it
  void setDrain(const SolidBox& region);
  void setGround(double z) { groundZ = z; }
  Tuning tuning;

  // One PBF step of exactly dt seconds.
  void step(double dt, const Vec3& gravity);

  // Coupling with the rigid-body Scene is not implemented yet: throws.
  void step(Scene& scene, double dt) const;

  // Drain: parked particles can be put back, e.g. at a fountain nozzle.
  size_t drainedCount() const { return parked.size(); }
  void respawn(const std::vector<Vec3>& positions, const Vec3& velocity);  // at most drainedCount()

  // Read access (copied from the GPU when needed). Parked particles keep their last values.
  size_t size() const { return x.size(); }  // all particles, including parked ones
  bool isActive(size_t i) const { return state[i] == pbf::kActive; }
  const std::vector<Vec3>& positions() const;
  const std::vector<Vec3>& velocities() const;
  const std::vector<double>& densities() const;  // from the last step
  std::vector<int> neighboursOf(size_t i) const;  // water neighbours from the last step
  const std::vector<Vec3>& boundaryParticles() const { return wallPositions; }
  const std::vector<SolidBox>& solids() const { return solidBoxes; }
  const FluidMaterial& materialUsed() const { return material; }
  double particleSpacing() const { return spacing; }  // rest distance between particles = h / 2
  double particleMass() const { return mass; }

 private:
  pbf::Params params(double dt, const Vec3& gravity) const;
  pbf::Water hostWater() const;
  pbf::Wall hostWall() const;
  void prepareGrid();  // sizes the bucket table and sorts the wall particles into it
  void stepCpu(const pbf::Params& c);
  void parkDrainedParticles();
  void markHostChanged() { hostCacheValid = false; }
  void downloadIfNeeded() const;
  void syncFromGpu() const;  // GPU -> host arrays (positions, velocities, densities, states)

  // Walls
  void rebuildBoundary();
  bool insideAnySolid(const Vec3& p) const;
  bool nearOpenSpace(const Vec3& p) const;

  FluidMaterial material;
  Device onDevice;
  double h, spacing, mass;
  double groundZ = -1e9;
  std::vector<SolidBox> solidBoxes;
  bool hasDrain = false;
  SolidBox drain;

  // Water, one entry per particle. With the GPU these are host copies, refreshed from the
  // GPU when read (hence mutable).
  mutable std::vector<pbf::F3> x, v, p, dp, vNew;
  mutable std::vector<float> lambda, density;
  mutable std::vector<uint8_t> state;
  std::vector<size_t> parked;  // particles waiting in the drain

  // Grid and neighbour lists
  uint32_t tableSize = 0;
  mutable std::vector<uint32_t> bucket;
  mutable std::vector<int> sorted, bucketStart, bucketEnd;
  mutable std::vector<int> neighbourCount, neighbours, wallCount, walls;

  // Wall particles, sorted by bucket
  std::vector<Vec3> wallPositions;
  std::vector<pbf::F3> wallX;
  std::vector<int> wallBucketStart, wallBucketEnd;

  // Double-precision copies for read access
  mutable bool hostCacheValid = false;
  mutable std::vector<Vec3> positionCache, velocityCache;
  mutable std::vector<double> densityCache;

  std::unique_ptr<FluidGpu> gpu;  // only used with Device::Gpu (CUDA builds)
};
}
