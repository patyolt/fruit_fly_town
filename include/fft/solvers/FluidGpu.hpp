#pragma once
#include "fft/solvers/FluidKernels.hpp"
#include <vector>
namespace fft {

// GPU (CUDA) copy of the fluid particles. Runs the same per-particle phases as the CPU
// (FluidKernels.hpp), one CUDA kernel per phase. Only built when CMake finds a CUDA compiler
// (FFT_CUDA). Deliberately free of Eigen and CUDA types so plain C++ can include it.
class FluidGpu {
 public:
  static bool available();  // a CUDA device is present
  FluidGpu() = default;
  ~FluidGpu();
  FluidGpu(const FluidGpu&) = delete;
  FluidGpu& operator=(const FluidGpu&) = delete;

  // Copies all particles, the (already bucket-sorted) wall particles and the body particles
  // (body-frame offsets, owners, weights) to the GPU and allocates the grid and neighbour
  // arrays for `tableSize` buckets.
  void upload(const pbf::Water& host, const pbf::Wall& hostWall, const pbf::Bodies& hostBodies, uint32_t tableSize, const std::vector<float>& terrain);
  bool hasData() const { return water.count > 0; }

  // One PBF step on the GPU. The rigid bodies (count <= kMaxBodies) are uploaded before and
  // downloaded after the step: their moves, turns and reaction sums come back in `rigid`.
  // With deformable bodies, bodyX (all body particles; the deformable ones placed by the host)
  // is uploaded first and the per-particle reactions come back in `reaction` (both nullptr
  // without deformables).
  void step(const pbf::Params& c, int iterations, pbf::RigidBody* rigid, int rigidCount,
            const pbf::F3* bodyX = nullptr, long long* reaction = nullptr);

  // Copies back to the host arrays of `host` (same sizes as uploaded).
  void downloadState(uint8_t* state) const;
  void downloadParticles(const pbf::Water& host) const;  // x, v, density, state, mass, diameter, energy
  void downloadNeighbours(const pbf::Water& host) const;
  int slotsTaken() const;  // spray: free slots the last step used (new parcels and splits)

  // Puts particles back (respawn after the drain): one upload and one kernel for all of them.
  void uploadParticles(const std::vector<int>& indices, const std::vector<pbf::F3>& positions,
                       const std::vector<pbf::F3>& velocities);

 private:
  void release();
  pbf::Water water{};  // pointers into GPU memory
  float* terrainGrid = nullptr;
  int *freeList = nullptr, *freeTaken = nullptr;  // spray: free slots of the step, slots taken
  int freeCount = 0;                              // free slots there were in the last step
  int* drainBudget = nullptr;  // the drain's budget for the current step
  double* ledger = nullptr;    // spray ledger of the current step (added to the host's sums after it)
  pbf::F3* wallX = nullptr;
  int *wallStart = nullptr, *wallEnd = nullptr;
  int wallCount = 0;
  pbf::Bodies bodies{};  // pointers into GPU memory
  uint32_t* sortKeys = nullptr;      // copy of the buckets, sorted together with `sorted`
  uint32_t* bodySortKeys = nullptr;  // same for the body particles
  char* respawnBuffer = nullptr;     // reused for uploadParticles (grows when needed)
  size_t respawnBytes = 0;
  uint32_t tableSize = 0;
};
}
