#include "fft/render/FluidSurface.hpp"
#define GLM_ENABLE_EXPERIMENTAL  // MC.h uses glm/gtx/norm.hpp
#define MC_IMPLEM_ENABLE
#include <MarchingCube/MC.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
namespace fft {

SurfaceMesh reconstructSurface(const std::vector<float>& particles, double spacing) {
  size_t count = particles.size() / 3;
  if (count == 0) return {};
  const double cell = spacing / 2, reach = 2 * spacing, radius = 0.75 * spacing;
  const int span = int(std::ceil(reach / cell));

  // The grid starts below the lowest particle with room for the kernel and one extra cell,
  // so every particle's kernel box starts at grid point 1 or later.
  double origin[3];
  for (int a = 0; a < 3; ++a) {
    double low = 1e30;
    for (size_t i = 0; i < count; ++i) low = std::min(low, double(particles[3 * i + a]));
    origin[a] = low - reach - cell;
  }

  // Only blocks of B^3 cells near water are filled (a lake is hundreds of metres wide but its
  // water a thin layer). Block b holds grid points b*B ... b*B + B; neighbouring blocks share
  // their face of points. Each block lists the particles whose kernel reaches its points, in
  // particle order, so a shared point gets bit-identical sums in both blocks and the marching
  // cubes vertices on a shared face coincide exactly.
  constexpr int B = 32;
  constexpr uint64_t kAxis = 1u << 21;
  std::unordered_map<uint64_t, std::vector<uint32_t>> lists;
  std::vector<int> centre(3 * count);
  for (size_t i = 0; i < count; ++i) {
    int lo[3], hi[3];
    for (int a = 0; a < 3; ++a) {
      int c = centre[3 * i + a] = int(std::lround((particles[3 * i + a] - origin[a]) / cell));
      lo[a] = (c - span - 1) / B;  // first block whose points reach c - span (c - span >= 1)
      hi[a] = (c + span) / B;
      if (uint64_t(hi[a]) >= kAxis) throw std::runtime_error("Water surface grid too large (particles far apart)");
    }
    for (int x = lo[0]; x <= hi[0]; ++x)
      for (int y = lo[1]; y <= hi[1]; ++y)
        for (int z = lo[2]; z <= hi[2]; ++z) lists[(uint64_t(x) * kAxis + uint64_t(y)) * kAxis + uint64_t(z)].push_back(uint32_t(i));
  }
  std::vector<uint64_t> keys;
  keys.reserve(lists.size());
  for (const auto& entry : lists) keys.push_back(entry.first);
  std::sort(keys.begin(), keys.end());  // deterministic output order

  // 1. Per block: weighted sums around each particle, then phi = |x - mean| - r (phi < 0 inside),
  // 2. marching cubes on phi = 0. MC.h winds its triangles counter-clockwise seen from
  //    positive phi (outside the water) and accumulates outward vertex normals (both checked by
  //    tests/test_surface.cpp).
  struct Block {
    int base[3];
    MC::mcMesh mesh;
  };
  std::vector<Block> blocks(keys.size());
  const int N = B + 1;
#pragma omp parallel
  {
    std::vector<double> weight(N * N * N), meanX(N * N * N), meanY(N * N * N), meanZ(N * N * N);
    std::vector<float> phi(N * N * N);
#pragma omp for schedule(dynamic)
    for (long b = 0; b < long(keys.size()); ++b) {
      Block& block = blocks[b];
      uint64_t key = keys[b];
      block.base[0] = int(key / (kAxis * kAxis)) * B;
      block.base[1] = int(key / kAxis % kAxis) * B;
      block.base[2] = int(key % kAxis) * B;
      std::fill(weight.begin(), weight.end(), 0.0);
      std::fill(meanX.begin(), meanX.end(), 0.0);
      std::fill(meanY.begin(), meanY.end(), 0.0);
      std::fill(meanZ.begin(), meanZ.end(), 0.0);
      auto index = [&](int x, int y, int z) { return (x * N + y) * N + z; };  // MC.h layout
      for (uint32_t i : lists.at(key)) {
        const float* p = &particles[3 * i];
        int lo[3], hi[3];
        for (int a = 0; a < 3; ++a) {
          lo[a] = std::max(centre[3 * i + a] - span - block.base[a], 0);
          hi[a] = std::min(centre[3 * i + a] + span - block.base[a], B);
        }
        for (int x = lo[0]; x <= hi[0]; ++x)
          for (int y = lo[1]; y <= hi[1]; ++y)
            for (int z = lo[2]; z <= hi[2]; ++z) {
              double dx = origin[0] + (block.base[0] + x) * cell - p[0];
              double dy = origin[1] + (block.base[1] + y) * cell - p[1];
              double dz = origin[2] + (block.base[2] + z) * cell - p[2];
              double d2 = (dx * dx + dy * dy + dz * dz) / (reach * reach);
              if (d2 >= 1) continue;
              double k = (1 - d2) * (1 - d2) * (1 - d2);
              int n = index(x, y, z);
              weight[n] += k;
              meanX[n] += k * p[0];
              meanY[n] += k * p[1];
              meanZ[n] += k * p[2];
            }
      }
      bool inside = false;
      for (int x = 0; x < N; ++x)
        for (int y = 0; y < N; ++y)
          for (int z = 0; z < N; ++z) {
            int n = index(x, y, z);
            if (weight[n] <= 0) {
              phi[n] = float(reach);  // no water nearby: outside
              continue;
            }
            double dx = origin[0] + (block.base[0] + x) * cell - meanX[n] / weight[n];
            double dy = origin[1] + (block.base[1] + y) * cell - meanY[n] / weight[n];
            double dz = origin[2] + (block.base[2] + z) * cell - meanZ[n] / weight[n];
            phi[n] = float(std::sqrt(dx * dx + dy * dy + dz * dz) - radius);
            inside |= phi[n] < 0;
          }
      if (inside) MC::marching_cube(phi.data(), 0, N, N, N, block.mesh);
    }
  }

  // 3. Join the blocks, welding the vertices on shared block faces (their normals add up).
  SurfaceMesh mesh;
  std::vector<double> normals;
  struct Position {  // global grid position in 1/1024 cells
    int64_t x, y, z;
    bool operator==(const Position&) const = default;
  };
  struct Hash {
    size_t operator()(const Position& p) const { return size_t((p.x * 73856093) ^ (p.y * 19349663) ^ (p.z * 83492791)); }
  };
  std::unordered_map<Position, uint32_t, Hash> shared;
  std::vector<uint32_t> remap;
  for (const Block& block : blocks) {
    const MC::mcMesh& mc = block.mesh;
    remap.resize(mc.vertices.size());
    for (size_t v = 0; v < mc.vertices.size(); ++v) {
      const glm::vec3& local = mc.vertices[v];
      bool onFace = false;
      for (int a = 0; a < 3; ++a) onFace |= local[a] == 0 || local[a] == B;
      uint32_t id = uint32_t(mesh.vertices.size() / 3);
      if (onFace) {
        auto at = [&](int a) { return int64_t(std::llround((block.base[a] + double(local[a])) * 1024)); };
        auto [it, added] = shared.try_emplace(Position{at(0), at(1), at(2)}, id);
        if (!added) {
          remap[v] = it->second;
          for (int a = 0; a < 3; ++a) normals[3 * it->second + a] += mc.normals[v][a];
          continue;
        }
      }
      remap[v] = id;
      for (int a = 0; a < 3; ++a) {
        mesh.vertices.push_back(float(origin[a] + cell * (block.base[a] + double(local[a]))));
        normals.push_back(mc.normals[v][a]);
      }
    }
    for (uint32_t i : mc.indices) mesh.triangles.push_back(remap[i]);
  }
  mesh.normals.resize(normals.size());
  for (size_t v = 0; v < normals.size(); v += 3) {
    double length = std::sqrt(normals[v] * normals[v] + normals[v + 1] * normals[v + 1] + normals[v + 2] * normals[v + 2]);
    for (int a = 0; a < 3; ++a) mesh.normals[v + a] = length > 0 ? float(normals[v + a] / length) : 0.0f;
  }
  return mesh;
}
}
