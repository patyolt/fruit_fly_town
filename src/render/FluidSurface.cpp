#include "fft/render/FluidSurface.hpp"
#define GLM_ENABLE_EXPERIMENTAL  // MC.h uses glm/gtx/norm.hpp
#define MC_IMPLEM_ENABLE
#include <MarchingCube/MC.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace fft {

SurfaceMesh reconstructSurface(const std::vector<float>& particles, double spacing) {
  size_t count = particles.size() / 3;
  if (count == 0) return {};
  const double cell = spacing / 2, reach = 2 * spacing, radius = 0.75 * spacing;

  // Grid around the particles with room for the kernel and one extra cell on each side.
  double low[3], high[3];
  for (int a = 0; a < 3; ++a) low[a] = 1e30, high[a] = -1e30;
  for (size_t i = 0; i < count; ++i)
    for (int a = 0; a < 3; ++a) {
      low[a] = std::min(low[a], double(particles[3 * i + a]));
      high[a] = std::max(high[a], double(particles[3 * i + a]));
    }
  double origin[3];
  size_t size[3];
  for (int a = 0; a < 3; ++a) {
    origin[a] = low[a] - reach - cell;
    size[a] = size_t(std::ceil((high[a] - low[a] + 2 * (reach + cell)) / cell)) + 1;
  }
  size_t points = size[0] * size[1] * size[2];
  if (points > 200'000'000) throw std::runtime_error("Water surface grid too large (particles far apart)");
  auto index = [&](size_t x, size_t y, size_t z) { return (x * size[1] + y) * size[2] + z; };  // MC.h layout

  // 1. Weighted sums around each particle, then phi = |x - mean| - r.
  std::vector<float> weight(points, 0), meanX(points, 0), meanY(points, 0), meanZ(points, 0);
  int span = int(std::ceil(reach / cell));
  for (size_t i = 0; i < count; ++i) {
    const float* p = &particles[3 * i];
    int c[3];
    for (int a = 0; a < 3; ++a) c[a] = int(std::lround((p[a] - origin[a]) / cell));
    for (int x = std::max(c[0] - span, 0); x <= std::min(c[0] + span, int(size[0]) - 1); ++x)
      for (int y = std::max(c[1] - span, 0); y <= std::min(c[1] + span, int(size[1]) - 1); ++y)
        for (int z = std::max(c[2] - span, 0); z <= std::min(c[2] + span, int(size[2]) - 1); ++z) {
          double dx = origin[0] + x * cell - p[0], dy = origin[1] + y * cell - p[1], dz = origin[2] + z * cell - p[2];
          double d2 = (dx * dx + dy * dy + dz * dz) / (reach * reach);
          if (d2 >= 1) continue;
          float k = float((1 - d2) * (1 - d2) * (1 - d2));
          size_t n = index(x, y, z);
          weight[n] += k;
          meanX[n] += k * p[0];
          meanY[n] += k * p[1];
          meanZ[n] += k * p[2];
        }
  }
  std::vector<float> phi(points);
  for (size_t x = 0; x < size[0]; ++x)
    for (size_t y = 0; y < size[1]; ++y)
      for (size_t z = 0; z < size[2]; ++z) {
        size_t n = index(x, y, z);
        if (weight[n] <= 0) {
          phi[n] = float(reach);  // no water nearby: outside
          continue;
        }
        double dx = origin[0] + x * cell - meanX[n] / weight[n];
        double dy = origin[1] + y * cell - meanY[n] / weight[n];
        double dz = origin[2] + z * cell - meanZ[n] / weight[n];
        phi[n] = float(std::sqrt(dx * dx + dy * dy + dz * dz) - radius);
      }

  // 2. Marching cubes on phi = 0. MC.h winds its triangles counter-clockwise seen from
  //    positive phi (outside the water), and its accumulated vertex normals point outwards
  //    too (both checked by tests/test_surface.cpp); they only need normalising.
  MC::mcMesh mc;
  MC::marching_cube(phi.data(), 0, MC::muint(size[0]), MC::muint(size[1]), MC::muint(size[2]), mc);
  SurfaceMesh mesh;
  mesh.vertices.reserve(3 * mc.vertices.size());
  mesh.normals.reserve(3 * mc.vertices.size());
  for (size_t v = 0; v < mc.vertices.size(); ++v) {
    const glm::vec3& n = mc.normals[v];
    float length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    for (int a = 0; a < 3; ++a) {
      mesh.vertices.push_back(float(origin[a] + cell * mc.vertices[v][a]));
      mesh.normals.push_back(length > 0 ? n[a] / length : 0);
    }
  }
  mesh.triangles.assign(mc.indices.begin(), mc.indices.end());
  return mesh;
}
}
