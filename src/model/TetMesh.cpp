#include "fft/model/TetMesh.hpp"
#include <algorithm>
#include <array>
#include <map>
#include <stdexcept>
namespace fft {

namespace {
double signedVolume(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
  return (b - a).dot((c - a).cross(d - a)) / 6;
}

// Unit icosphere: the icosahedron, each triangle split into four `refinement` times.
void icosphere(int refinement, std::vector<Vec3>& points, std::vector<Eigen::Vector3i>& triangles) {
  const double t = (1 + std::sqrt(5.0)) / 2;
  points = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t},
            {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
  for (Vec3& p : points) p.normalize();
  triangles = {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
               {11, 10, 2}, {10, 7, 6}, {7, 1, 8},  {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
               {3, 8, 9},  {4, 9, 5},  {2, 4, 11}, {6, 2, 10}, {8, 6, 7},   {9, 8, 1}};
  for (int level = 0; level < refinement; ++level) {
    std::map<std::pair<int, int>, int> middle;
    auto midpoint = [&](int a, int b) {
      auto key = std::minmax(a, b);
      auto it = middle.find(key);
      if (it != middle.end()) return it->second;
      points.push_back((points[a] + points[b]).normalized());
      return middle[key] = int(points.size() - 1);
    };
    std::vector<Eigen::Vector3i> finer;
    for (const auto& f : triangles) {
      int ab = midpoint(f[0], f[1]), bc = midpoint(f[1], f[2]), ca = midpoint(f[2], f[0]);
      finer.push_back({f[0], ab, ca});
      finer.push_back({f[1], bc, ab});
      finer.push_back({f[2], ca, bc});
      finer.push_back({ab, bc, ca});
    }
    triangles = finer;
  }
}
}  // namespace

TetMesh TetMesh::sphere(double radius, int refinement, int shells) {
  if (!(radius > 0) || refinement < 0 || refinement > 4 || shells < 1)
    throw std::runtime_error("TetMesh::sphere: invalid radius, refinement (0..4) or shell count");
  std::vector<Vec3> unit;
  std::vector<Eigen::Vector3i> triangles;
  icosphere(refinement, unit, triangles);
  const int n = int(unit.size());

  TetMesh mesh;
  mesh.vertices.push_back(Vec3::Zero());  // centre
  for (int s = 1; s <= shells; ++s)
    for (const Vec3& u : unit) mesh.vertices.push_back(radius * s / shells * u);
  auto id = [&](int shell, int v) { return 1 + (shell - 1) * n + v; };  // shell 1..shells

  for (Eigen::Vector3i f : triangles) {
    mesh.tets.push_back({0, id(1, f[0]), id(1, f[1]), id(1, f[2])});
    // Prism between shells s and s+1 over the triangle a < b < c (primes: outer shell).
    // Every quad side is split along the diagonal from its smaller inner vertex, so two
    // prisms sharing a side split it the same way: (a b c c') (a b b' c') (a a' b' c').
    std::sort(f.data(), f.data() + 3);
    int a = f[0], b = f[1], c = f[2];
    for (int s = 1; s < shells; ++s) {
      mesh.tets.push_back({id(s, a), id(s, b), id(s, c), id(s + 1, c)});
      mesh.tets.push_back({id(s, a), id(s, b), id(s + 1, b), id(s + 1, c)});
      mesh.tets.push_back({id(s, a), id(s + 1, a), id(s + 1, b), id(s + 1, c)});
    }
  }
  mesh.orientAndFindSurface();
  return mesh;
}

TetMesh TetMesh::box(const Vec3& lo, const Vec3& hi, int nx, int ny, int nz) {
  if (nx < 1 || ny < 1 || nz < 1 || !((hi - lo).array() > 0).all()) throw std::runtime_error("TetMesh::box: invalid box");
  TetMesh mesh;
  auto id = [&](int i, int j, int k) { return i + (nx + 1) * (j + (ny + 1) * k); };
  for (int k = 0; k <= nz; ++k)
    for (int j = 0; j <= ny; ++j)
      for (int i = 0; i <= nx; ++i)
        mesh.vertices.push_back(lo + Vec3(double(i) / nx, double(j) / ny, double(k) / nz).cwiseProduct(hi - lo));
  // Kuhn split: one tet per order of the three axes, walking from corner (0,0,0) to (1,1,1).
  const int orders[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
  for (int k = 0; k < nz; ++k)
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i)
        for (const auto& order : orders) {
          int c[3] = {i, j, k};
          Eigen::Vector4i t;
          t[0] = id(c[0], c[1], c[2]);
          for (int s = 0; s < 3; ++s) {
            ++c[order[s]];
            t[s + 1] = id(c[0], c[1], c[2]);
          }
          mesh.tets.push_back(t);
        }
  mesh.orientAndFindSurface();
  return mesh;
}

double TetMesh::volume() const {
  double sum = 0;
  for (const auto& t : tets) sum += signedVolume(vertices[t[0]], vertices[t[1]], vertices[t[2]], vertices[t[3]]);
  return sum;
}

void TetMesh::orientAndFindSurface() {
  for (auto& t : tets)
    if (signedVolume(vertices[t[0]], vertices[t[1]], vertices[t[2]], vertices[t[3]]) < 0) std::swap(t[2], t[3]);
  // Faces opposite each vertex, wound so the normal points away from that vertex (outwards
  // for a positively oriented tet). A face shared by two tets is interior.
  std::map<std::array<int, 3>, std::pair<Eigen::Vector3i, int>> faces;
  const int opposite[4][3] = {{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}};
  for (const auto& t : tets)
    for (const auto& o : opposite) {
      Eigen::Vector3i f(t[o[0]], t[o[1]], t[o[2]]);
      std::array<int, 3> key = {f[0], f[1], f[2]};
      std::sort(key.begin(), key.end());
      auto& entry = faces[key];
      entry.first = f;
      ++entry.second;
    }
  surface.clear();
  for (const auto& [key, entry] : faces)
    if (entry.second == 1) surface.push_back(entry.first);
}
}
