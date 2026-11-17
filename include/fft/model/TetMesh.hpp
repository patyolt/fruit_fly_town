#pragma once
#include "fft/model/Body.hpp"
#include <vector>
namespace fft {

// A tetrahedral mesh in its rest (undeformed) configuration, for DeformableBody.
// Tets are positively oriented: (x1 - x0) . ((x2 - x0) x (x3 - x0)) > 0. The surface
// triangles are the tet faces that belong to exactly one tet, wound counter-clockwise seen
// from outside (normals point out).
struct TetMesh {
  std::vector<Vec3> vertices;
  std::vector<Eigen::Vector4i> tets;
  std::vector<Eigen::Vector3i> surface;

  // A ball of the given radius: a central vertex and `shells` concentric icospheres
  // (icosahedron subdivided `refinement` times, projected to the sphere) joined by prisms,
  // each split into three tets with a split that matches on shared faces.
  // refinement 1, shells 3: 127 vertices, 560 tets.
  static TetMesh sphere(double radius, int refinement = 1, int shells = 3);

  double volume() const;           // sum of the tet volumes
  void orientAndFindSurface();     // flips negative tets, rebuilds `surface`
};
}
