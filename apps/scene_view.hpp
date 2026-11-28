// Drawing a scene's bodies in Polyscope: shared by the editor's live playback and its replay of
// saved runs (replay_view.hpp). Only drawing, no physics.
#pragma once
#include "fft/model/Scene.hpp"
#include <polyscope/group.h>
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <algorithm>
#include <cmath>

namespace fft_view {
using fft::Vec3;

// The 8 corners of a box in world space. Bit 0/1/2 of the index picks -x/+x, -y/+y, -z/+z.
inline Eigen::MatrixXd boxVertices(const fft::Body& b) {
  Eigen::MatrixXd v(8, 3);
  for (int i = 0; i < 8; ++i) {
    Vec3 corner((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1);
    Vec3 local = corner.cwiseProduct(b.size) / 2;
    v.row(i) = (b.position + b.rotation * local).transpose();
  }
  return v;
}

// Two triangles per box side, indexing the corners from boxVertices().
inline Eigen::MatrixXi boxFaces() {
  Eigen::MatrixXi f(12, 3);
  f << 0, 2, 3,  0, 3, 1,   // -z
       4, 5, 7,  4, 7, 6,   // +z
       0, 1, 5,  0, 5, 4,   // -y
       2, 6, 7,  2, 7, 3,   // +y
       0, 4, 6,  0, 6, 2,   // -x
       1, 3, 7,  1, 7, 5;   // +x
  return f;
}

// Volume of a body (m^3): box edges multiplied, or 4/3 pi r^3.
inline double volume(const fft::Body& b) {
  return b.shape == "box" ? b.size.prod() : 4. / 3 * M_PI * b.radius * b.radius * b.radius;
}

inline glm::vec3 color(const fft::Body& b) {
  if (b.kind == "fruit") return {.85f, .15f, .08f};
  if (b.kind == "fly") return {.1f, .1f, .15f};
  return {.55f, .35f, .18f};
}

// Register every body as a Polyscope structure (boxes as meshes, spheres as point clouds).
inline void rebuild(const fft::Scene& s) {
  polyscope::removeAllStructures();
  polyscope::removeAllGroups();
  polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
  polyscope::options::groundPlaneHeight = float(s.ground_z);
  // All bodies in one group: Polyscope's "Structures" panel then shows one "bodies" entry
  // (show/hide all) instead of listing every body again; bodies are edited in the right panel.
  polyscope::Group* group = polyscope::createGroup("bodies");
  group->setHideDescendantsFromStructureLists(true)->setShowChildDetails(false);
  for (const auto& b : s.bodies) {
    if (b.shape == "box") {
      auto* mesh = polyscope::registerSurfaceMesh(b.id, boxVertices(b), boxFaces());
      mesh->setSurfaceColor(color(b));
      group->addChildStructure(*mesh);
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* c = polyscope::registerPointCloud(b.id, p);
      c->setPointRadius(b.radius, false);
      c->setPointColor(color(b));
      group->addChildStructure(*c);
    }
  }
  // Polyscope sizes the ground checkerboard (it fades out at ~4 length scales from the
  // centre) by the largest single structure, i.e. one brick. Use the whole scene instead.
  polyscope::options::automaticallyComputeSceneExtents = true;
  polyscope::updateStructureExtents();
  auto [lo, hi] = polyscope::state::boundingBox;
  polyscope::state::lengthScale = std::max(polyscope::state::lengthScale, glm::length(hi - lo));
  polyscope::options::automaticallyComputeSceneExtents = false;
}

// Move the registered structures to the bodies' current poses (and sizes, for shrinking fruit).
inline void update(const fft::Scene& s) {
  for (const auto& b : s.bodies) {
    if (b.shape == "box") {
      polyscope::getSurfaceMesh(b.id)->updateVertexPositions(boxVertices(b));
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* cloud = polyscope::getPointCloud(b.id);
      cloud->updatePointPositions(p);
      cloud->setPointRadius(b.radius, false);  // fruit shrinks while bitten
      cloud->setEnabled(!b.removed);           // and disappears once eaten
    }
  }
}
}  // namespace fft_view
