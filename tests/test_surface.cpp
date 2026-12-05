// Water surface reconstruction (scalar field + marching cubes) for the Blender renderer.
#include "check.hpp"
#include "fft/render/FluidSurface.hpp"
#include <cstdio>
#include <map>
#include <utility>

namespace {
// Volume enclosed by a closed mesh (divergence theorem); positive if the triangles face out.
double enclosedVolume(const fft::SurfaceMesh& m) {
  double volume = 0;
  for (size_t t = 0; t < m.triangles.size(); t += 3) {
    const float* a = &m.vertices[3 * m.triangles[t]];
    const float* b = &m.vertices[3 * m.triangles[t + 1]];
    const float* c = &m.vertices[3 * m.triangles[t + 2]];
    volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
  }
  return volume;
}

// Closed and consistently wound: every directed edge appears once and its reverse once.
bool closedAndConsistent(const fft::SurfaceMesh& m) {
  std::map<std::pair<uint32_t, uint32_t>, int> edges;
  for (size_t t = 0; t < m.triangles.size(); t += 3)
    for (int e = 0; e < 3; ++e) ++edges[{m.triangles[t + e], m.triangles[t + (e + 1) % 3]}];
  for (const auto& [edge, n] : edges)
    if (n != 1 || edges.count({edge.second, edge.first}) == 0) return false;
  return true;
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);  // measurements are printed even if a check fails
  const double spacing = 0.05, radius = 0.2;

  // 1. A ball of particles on the rest lattice: a closed, outward-facing surface around about
  //    the water's volume (each particle stands for spacing^3).
  std::vector<float> ball;
  for (int i = -6; i <= 6; ++i)
    for (int j = -6; j <= 6; ++j)
      for (int k = -6; k <= 6; ++k)
        if ((i * i + j * j + k * k) * spacing * spacing <= radius * radius)
          for (int a : {i, j, k}) ball.push_back(float(a * spacing));
  size_t count = ball.size() / 3;
  fft::SurfaceMesh mesh = fft::reconstructSurface(ball, spacing);
  double volume = enclosedVolume(mesh), water = count * spacing * spacing * spacing;
  int outward = 0;
  for (size_t v = 0; v < mesh.vertices.size(); v += 3) {
    double dot = 0;
    for (int a = 0; a < 3; ++a) dot += mesh.vertices[v + a] * mesh.normals[v + a];
    outward += dot > 0;
  }
  std::printf("ball: %zu particles, %zu vertices, %zu triangles, volume %.4f m^3 (water %.4f m^3, %+.0f%%), %d of %zu normals out\n",
              count, mesh.vertices.size() / 3, mesh.triangles.size() / 3, volume, water, 100 * (volume / water - 1),
              outward, mesh.vertices.size() / 3);
  require(!mesh.triangles.empty(), "A ball of water must give a surface");
  require(closedAndConsistent(mesh), "The surface of a ball must be closed and consistently wound");
  require(volume > 0, "Triangles must face out of the water");
  require(std::abs(volume / water - 1) < 0.25, "The surface must enclose about the water's volume");
  require(outward == int(mesh.vertices.size() / 3), "Every normal of a ball must point outwards");

  // 2. A lone drop stays visible as a small closed sphere.
  fft::SurfaceMesh drop = fft::reconstructSurface({1, 2, 3}, spacing);
  double dropVolume = enclosedVolume(drop);
  std::printf("drop: %zu triangles, volume %.2e m^3 (sphere of 0.75 spacing: %.2e m^3)\n", drop.triangles.size() / 3,
              dropVolume, 4.0 / 3 * M_PI * std::pow(0.75 * spacing, 3));
  require(!drop.triangles.empty() && closedAndConsistent(drop) && dropVolume > 0, "A single drop must stay visible");

  // 3. A wide, shallow pool (about 7 by 5 blocks of the sparse grid) and a drop far away from
  //    it: the block meshes weld into closed, consistently wound surfaces around the water.
  std::vector<float> pool;
  for (int i = 0; i < 100; ++i)
    for (int j = 0; j < 70; ++j)
      for (int k = 0; k < 5; ++k)
        for (int a : {i, j, k}) pool.push_back(float(a * spacing));
  water = pool.size() / 3 * spacing * spacing * spacing;
  for (float v : {40.f, -25.f, 3.f}) pool.push_back(v);
  fft::SurfaceMesh wide = fft::reconstructSurface(pool, spacing);
  double wideVolume = enclosedVolume(wide);
  std::printf("pool: %zu particles, %zu triangles, volume %.3f m^3 (water %.3f m^3, %+.0f%%)\n", pool.size() / 3,
              wide.triangles.size() / 3, wideVolume, water, 100 * (wideVolume / water - 1));
  require(closedAndConsistent(wide), "Block meshes must weld into a closed surface");
  require(std::abs(wideVolume / water - 1) < 0.25, "The pool's surface must enclose about the water's volume");

  // 4. No particles: no surface.
  require(fft::reconstructSurface({}, spacing).triangles.empty(), "No water, no surface");
}
