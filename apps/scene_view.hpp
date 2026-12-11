// Drawing a scene's bodies in Polyscope: shared by the editor's live playback and its replay of
// saved runs (replay_view.hpp). Only drawing, no physics.
#pragma once
#include "fft/model/Scene.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/model/SolidBox.hpp"
#include <polyscope/group.h>
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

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
  if (b.kind == "fruit" && b.soft) return {.75f, .2f, .45f};
  if (b.kind == "fruit") return {.85f, .15f, .08f};
  if (b.kind == "fly") return {.1f, .1f, .15f};
  return {.55f, .35f, .18f};
}

// Boxes as one transparent mesh (the basin of the scene's water).
inline void drawBoxes(const std::string& name, const std::vector<fft::SolidBox>& boxes, glm::vec3 colour, float transparency) {
  Eigen::MatrixXd v(8 * boxes.size(), 3);
  Eigen::MatrixXi f(12 * boxes.size(), 3);
  Eigen::MatrixXi faces = boxFaces();
  for (size_t k = 0; k < boxes.size(); ++k) {
    fft::Body b;
    b.shape = "box", b.position = (boxes[k].min + boxes[k].max) / 2, b.size = boxes[k].max - boxes[k].min;
    v.middleRows(8 * long(k), 8) = boxVertices(b);
    f.middleRows(12 * long(k), 12) = faces.array() + int(8 * k);
  }
  auto* mesh = polyscope::registerSurfaceMesh(name, v, f);
  mesh->setSurfaceColor(colour);
  mesh->setTransparency(transparency);
}

// Bonded boxes (Body::bond_group, e.g. the ~58 000 bricks and timbers of the tower houses) are
// drawn as one mesh per group: one Polyscope structure per brick takes minutes to register.
// Per group: its mesh's name and the indices of its bodies in Scene::bodies.
struct BoxGroup {
  std::string name;
  std::vector<size_t> bodies;
};
inline std::vector<BoxGroup> boxGroups;

inline Eigen::MatrixXd groupVertices(const fft::Scene& s, const BoxGroup& g) {
  Eigen::MatrixXd v(8 * g.bodies.size(), 3);
  for (size_t k = 0; k < g.bodies.size(); ++k) v.middleRows(8 * long(k), 8) = boxVertices(s.bodies[g.bodies[k]]);
  return v;
}

// Register every body as a Polyscope structure (boxes as meshes, spheres as point clouds; bonded
// boxes one mesh per group), and the scene's water: the basin, and (until a simulation runs)
// the water block it starts with.
inline void rebuild(const fft::Scene& s) {
  polyscope::removeAllStructures();
  polyscope::removeAllGroups();
  if (s.lakeTerrain) {
    using Terrain = fft::LakeTerrain;
    std::vector<glm::vec3> vertices, colors;
    std::vector<std::array<int,3>> faces, wetFaces;
    std::vector<glm::vec3> surface;
    const glm::vec3 palette[] = {{.29,.45,.16},{.28,.19,.12},{.58,.71,.35},{.43,.43,.40}};
    for (int j=0;j<Terrain::width;++j) for (int i=0;i<Terrain::width;++i) {
      double x=i*Terrain::cell-Terrain::radius, y=j*Terrain::cell-Terrain::radius;
      int k=j*Terrain::width+i, n=Terrain::width;
      vertices.emplace_back(x,y,Terrain::heights()[k]);
      if (s.water) surface.emplace_back(x,y,Terrain::sample(x,y).surface);
      if (i+1==n || j+1==n || std::hypot(x+.25,y+.25)>Terrain::radius-.5) continue;
      faces.push_back({k,k+1,k+n+1});
      faces.push_back({k,k+n+1,k+n});
      auto centre = Terrain::sample(x+.25,y+.25);
      colors.insert(colors.end(),2,palette[centre.cover]);
      if (s.water && centre.surface-centre.bed > s.water->material.smoothing_radius*.25)
        wetFaces.insert(wetFaces.end(),faces.end()-2,faces.end());
    }
    if (!wetFaces.empty()) polyscope::registerSurfaceMesh("water (start)",surface,wetFaces)->setSurfaceColor({.15,.48,.65});
    polyscope::registerSurfaceMesh("Terrain",vertices,faces)->addFaceColorQuantity("Ground cover",colors)->setEnabled(true);
  } else if (s.water) {
    drawBoxes("basin", s.water->solids, {.62f, .6f, .56f}, .35f);
    drawBoxes("water (start)", {{s.water->waterMin, s.water->waterMax}}, {.25f, .5f, .9f}, .25f);
  }
  polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
  polyscope::options::groundPlaneHeight = float(s.ground_z);
  // All bodies in one group: Polyscope's "Structures" panel then shows one "bodies" entry
  // (show/hide all) instead of listing every body again; bodies are edited in the right panel.
  polyscope::Group* group = polyscope::createGroup("bodies");
  group->setHideDescendantsFromStructureLists(true)->setShowChildDetails(false);
  boxGroups.clear();
  for (size_t i = 0; i < s.bodies.size(); ++i) {
    const fft::Body& b = s.bodies[i];
    if (b.shape != "box" || b.bond_group.empty()) continue;
    auto it = std::find_if(boxGroups.begin(), boxGroups.end(), [&](const BoxGroup& g) { return g.name == b.bond_group; });
    if (it == boxGroups.end()) it = boxGroups.insert(boxGroups.end(), {b.bond_group, {}});
    it->bodies.push_back(i);
  }
  for (const BoxGroup& g : boxGroups) {
    Eigen::MatrixXi f(12 * g.bodies.size(), 3);
    Eigen::MatrixXi faces = boxFaces();
    for (size_t k = 0; k < g.bodies.size(); ++k) f.middleRows(12 * long(k), 12) = faces.array() + int(8 * k);
    auto* mesh = polyscope::registerSurfaceMesh(g.name, groupVertices(s, g), f);
    mesh->setSurfaceColor(color(s.bodies[g.bodies[0]]));
    group->addChildStructure(*mesh);
  }
  for (const auto& b : s.bodies) {
    if (b.shape == "box" && !b.bond_group.empty()) continue;  // in its group's mesh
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
// The basin's boxes are drawn once (rebuild); a soft fruit is drawn by its mesh (world_view.hpp)
// once that exists, so its sphere is hidden then.
// moved (replay): per body whether it changed; only those bodies and the groups holding one are
// sent to Polyscope again (resting towers stay as they are).
inline void update(const fft::Scene& s, const std::vector<char>* moved = nullptr) {
  auto changed = [&](size_t i) { return !moved || (*moved)[i]; };
  for (const BoxGroup& g : boxGroups)
    if (std::any_of(g.bodies.begin(), g.bodies.end(), changed))
      polyscope::getSurfaceMesh(g.name)->updateVertexPositions(groupVertices(s, g));
  for (size_t i = 0; i < s.bodies.size(); ++i) {
    const fft::Body& b = s.bodies[i];
    if (b.kind == "basin" || !changed(i)) continue;
    if (b.shape == "box" && !b.bond_group.empty()) continue;  // moved with its group's mesh
    if (b.shape == "box") {
      polyscope::getSurfaceMesh(b.id)->updateVertexPositions(boxVertices(b));
      polyscope::getSurfaceMesh(b.id)->setEnabled(!b.removed);  // not spawned yet (or eaten): hidden
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* cloud = polyscope::getPointCloud(b.id);
      cloud->updatePointPositions(p);
      cloud->setPointRadius(b.radius, false);  // fruit shrinks while bitten
      cloud->setEnabled(!b.removed && !(b.soft && polyscope::hasSurfaceMesh(b.id + " (soft)")));  // eaten: gone
    }
  }
}
}  // namespace fft_view
