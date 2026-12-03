#pragma once
#include "fft/materials/FluidMaterial.hpp"
#include "fft/model/DeformableBody.hpp"
#include "fft/model/Body.hpp"
#include "fft/model/SolidBox.hpp"
#include "fft/solvers/FluidKernels.hpp"
#include <functional>
#include <memory>
#include <vector>
namespace fft {
class FluidGpu;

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
//  - Rigid bodies (two-way coupling, spheres): each body is sampled by two shells of body
//    particles that count in the water density like walls. Every correction a body causes
//    on the water (density constraint and collisions) is given back to the body with the
//    opposite sign, divided by its mass and inertia, inside every iteration; the body's
//    particles then move with it. Bodies also collide with the basin through their
//    particles. Gravity, integration, the ground and sphere-sphere contacts stay with
//    RigidBodySolver, which runs before the fluid step (see step(dt, gravity, bodies)).
//  - Deformable bodies (two-way coupling, any tet mesh): two layers of body particles, half
//    and one and a half spacings inside the rest surface, are embedded in the tets with
//    barycentric weights and follow the deformed mesh. They count in the water density, and
//    water keeps one spacing away from them. The reaction of every correction they cause is
//    summed per particle and spread over the tet's four vertices with the same weights; after
//    the step it changes the vertices' velocities and positions (like the rigid bodies'
//    moved / dt). DeformableSolver and DeformableContact run before the fluid step.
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
    double bodyCoupling = 1;        // share of the water's reaction applied to rigid bodies (1 = all)
    double groundFriction = .5;     // mu of water on the ground (only water outside the basin touches it)
    // Deformable body particles per spacing along each side of a surface triangle (read by
    // addDeformable). At 1 they are ~1 spacing apart and water sits in the dips between them:
    // at h <= 0.05 m drops stick to a floating fruit and it floats ~10 points too deep (79% vs
    // 70%); 1.5 fixes both (floats like a rigid sphere). At h = 0.1 m, 1.5 gives a held,
    // submerged sphere ~13% more buoyancy than rho g V (1: -1%), so 1 stays the default.
    double deformableSampling = 1;
    // Cohesion: PBF's density constraint C = rho/rho0 - 1 also pulls thin water together (C < 0).
    // That pull is a position correction per step, so with more steps per second it grows (~1/dt^2)
    // and water turns sticky (at 480 steps/s a fountain jet becomes a gel-like blob). The pull is
    // scaled by cohesionFactor(dt) = cohesion * min(1, (dt / cohesionReferenceTimestep)^cohesionExponent);
    // the compression side (C > 0) is untouched. Exponent 3 matched 240 steps/s's jet at 480
    // (exponent 0: no automatic scaling). See README, "Sticky water".
    double cohesion = 1;
    double cohesionExponent = 3;
    double cohesionReferenceTimestep = 1.0 / 240;  // where the tuning above was found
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
  // At most this many particles enter the drain in each following step (-1: no limit).
  // A steady budget turns the drain into a steady sink instead of an on/off pulse.
  void setDrainBudget(int particles) { drainBudget = particles; }
  void setHeightfield(const std::vector<float>& heights, int width, double origin, double cell);
  void setGround(double z) { groundZ = z; }
  // A rigid body coupled with the water (a sphere or a box, at most kMaxBodies at a time).
  // Returns its index; step() then expects the bodies in this order. Fixed bodies
  // (Body::fixed, e.g. kinematic ones moved by the caller) push the water and have the
  // water's force measured, but never move.
  size_t addBody(const Body& body);
  // Removes all rigid bodies (deformables stay), e.g. to couple a different set of bodies
  // from the next step on. The grid and GPU buffers are rebuilt in the next step.
  void clearRigidBodies();
  // Deformable d was scaled by `factor` (DeformableBody::scale): its particles keep their
  // embedding (they follow the mesh) and their weights scale with the surface area.
  void scaleDeformable(size_t d, double factor);
  // Deformable d leaves the water (e.g. an eaten fruit); later ones move down one index.
  void removeDeformable(size_t d);
  // A deformable body coupled with the water. Returns its index; step() then expects the
  // deformables in this order (the mesh must stay the same, the state may change).
  size_t addDeformable(const DeformableBody& body);
  Tuning tuning;

  // One PBF step of exactly dt seconds, without rigid bodies.
  void step(double dt, const Vec3& gravity);

  // One coupled step. The bodies must already be advanced by RigidBodySolver::step (their
  // predicted pose); the water then moves them and changes their velocities.
  void step(double dt, const Vec3& gravity, std::vector<Body>& bodies);
  // Same with deformable bodies (already advanced by DeformableSolver and their contacts):
  // the water's reaction changes their vertex velocities and positions.
  void step(double dt, const Vec3& gravity, std::vector<Body>& bodies, const std::vector<DeformableBody*>& deformables);


  // The factor on the density constraint where water is too thin (see Tuning::cohesion).
  double cohesionFactor(double dt) const;

  // Optional: water farther than `metres` sideways outside the basin (the x-y extent of the
  // solids) leaves the simulation like drained water, so a fountain pumps it back. Negative: off
  // (the default). Measured from the basin, not from where the water started.
  void removeWaterBeyond(double metres) { removeBeyond = metres; }
  double removalDistance() const { return removeBeyond; }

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

  // Rigid bodies
  size_t bodyCount() const { return rigid.size(); }
  std::vector<Vec3> bodyParticles() const;  // world positions after the last step
  Vec3 bodyForce(size_t body) const { return force[body]; }    // N, from the water, last step
  Vec3 bodyTorque(size_t body) const { return torque[body]; }  // N m about the centre, last step

  // Deformable bodies
  size_t deformableCount() const { return deformableForces.size(); }
  std::vector<Vec3> deformableParticles() const;  // world positions in the last step
  // The water's force on each vertex in the last step (N) and its sum.
  const std::vector<Vec3>& deformableVertexForces(size_t d) const { return deformableForces[d]; }
  Vec3 deformableForce(size_t d) const;

 private:
  pbf::Params params(double dt, const Vec3& gravity) const;
  pbf::Water hostWater() const;
  pbf::Wall hostWall() const;
  pbf::Bodies hostBodies() const;
  void prepareGrid();  // sizes the bucket table and sorts the wall particles into it
  void stepCpu(const pbf::Params& c);
  void sortBodyParticles(const pbf::Params& c);
  void parkDrainedParticles();
  void applyDeformableReactions(double dt, const std::vector<DeformableBody*>& deformables);
  void markHostChanged() { hostCacheValid = false; }
  void keepBodyParticles(const std::function<bool(size_t)>& keep);  // drops the others, remaps the embeddings
  void downloadIfNeeded() const;
  void syncFromGpu() const;  // GPU -> host arrays (positions, velocities, densities, states)

  // Walls
  void rebuildBoundary();
  bool insideAnySolid(const Vec3& p) const;
  bool nearOpenSpace(const Vec3& p) const;

  FluidMaterial material;
  Device onDevice;
  double h, spacing, mass;
  std::vector<float> terrain;
  int terrainWidth = 0;
  float terrainOrigin = 0, terrainCell = 1;
  double groundZ = -1e9;
  std::vector<SolidBox> solidBoxes;
  bool hasDrain = false;
  int drainBudget = -1;
  mutable int drainBudgetLeft = 0;  // counted down by the CPU kernels during a step
  SolidBox drain;
  double removeBeyond = -1;  // m outside the basin, < 0: off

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
  mutable std::vector<int> neighbourCount, neighbours, wallCount, walls, bodyNeighbourCount, bodyNeighbours;

  // Wall particles, sorted by bucket
  std::vector<Vec3> wallPositions;
  std::vector<pbf::F3> wallX;
  std::vector<int> wallBucketStart, wallBucketEnd;

  // Rigid bodies and their particles (body frame offsets, owner, volume weight; world
  // positions and grid are recomputed every step)
  mutable std::vector<pbf::RigidBody> rigid;
  std::vector<pbf::F3> bodyLocal;
  std::vector<int> bodyOwner;
  std::vector<float> bodyWeight;
  std::vector<float> bodyReach;  // keep-out distance factor (deformable particles; scaled with the body)
  mutable std::vector<pbf::F3> bodyX;
  mutable std::vector<uint32_t> bodyBucket;
  mutable std::vector<int> bodySorted, bodyBucketStart, bodyBucketEnd;
  std::vector<Vec3> force, torque;
  mutable std::vector<long long> bodyReaction;  // per body particle (deformables only), 3 each

  // Deformable body particles: which deformable, tet and barycentric weights
  struct Embedding {
    int deformable, tet, particle;
    Eigen::Vector4d weight;
  };
  std::vector<Embedding> embedded;
  std::vector<size_t> deformableVertexCount;
  std::vector<std::vector<Vec3>> deformableForces;

  // Double-precision copies for read access
  mutable bool hostCacheValid = false;
  mutable std::vector<Vec3> positionCache, velocityCache;
  mutable std::vector<double> densityCache;

  std::unique_ptr<FluidGpu> gpu;  // only used with Device::Gpu (CUDA builds)
};
}
