#include "fft/model/SoftFruits.hpp"
#include "fft/interactions/DeformableContact.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include <algorithm>
namespace fft {

SoftFruits::SoftFruits(Scene& scene) {
  for (size_t i = 0; i < scene.bodies.size(); ++i)
    if (!scene.bodies[i].removed) add(scene, i);
  updateStandIns(scene);
}

bool SoftFruits::add(Scene& scene, size_t i) {
  Body& b = scene.bodies[i];
  if (b.kind != "fruit" || b.material.empty()) return false;
  const auto* material = std::get_if<DeformableMaterial>(&scene.materials.at(b.material));
  if (!material) return false;
  DeformableBody mesh(TetMesh::sphere(b.radius, scene.fruit_mesh_refinement, scene.fruit_mesh_layers), *material);
  // The mesh in the body's pose, with its velocity (spin: v + w x r).
  Eigen::Matrix3d R = b.rotation.toRotationMatrix();
  for (size_t v = 0; v < mesh.x.size(); ++v) {
    Vec3 r = R * mesh.x[v];
    mesh.x[v] = b.position + r;
    mesh.v[v] = b.velocity + b.angular_velocity.cross(r);
  }
  b.soft = true;
  b.mass = mesh.totalMass();  // the material's density decides the mass
  fruits.push_back({i, std::move(mesh), b.radius});
  return true;
}

void SoftFruits::step(Scene& scene, const std::vector<SolidBox>& obstacles, double dt) {
  lastContactImpulse.setZero();
  for (Fruit& f : fruits) {
    // Broad phase: only the rigid bodies whose box overlaps the fruit's (grown by how far either
    // can move in this step, at most 20 m/s, plus a margin) can touch it.
    Vec3 lo = f.mesh.x.front(), hi = lo;
    for (const Vec3& p : f.mesh.x) lo = lo.cwiseMin(p), hi = hi.cwiseMax(p);
    double reach = .05 + 20 * dt;
    std::vector<int> near;
    for (size_t i = 0; i < scene.bodies.size(); ++i) {
      const Body& b = scene.bodies[i];
      if (b.removed || b.soft) continue;
      Vec3 blo, bhi;
      b.bounds(blo, bhi);
      if ((blo.array() <= hi.array() + reach).all() && (bhi.array() >= lo.array() - reach).all()) near.push_back(int(i));
    }
    DeformableContact contacts(scene.ground_z, obstacles, scene.bodies, false, {}, &near);
    contacts.terrain = scene.lakeTerrain;
    DeformableSolver{}.step(f.mesh, dt, scene.gravity, {}, &contacts);
    lastContactImpulse += contacts.rigidImpulse() + contacts.staticImpulse();
  }
}

std::vector<size_t> SoftFruits::followBites(Scene& scene) {
  std::vector<size_t> eaten;
  for (size_t k = 0; k < fruits.size(); ++k) {
    Fruit& f = fruits[k];
    const Body& b = scene.bodies[f.body];
    if (b.removed) {
      eaten.push_back(k);
      continue;
    }
    if (b.radius < f.radius - 1e-12) {
      f.mesh.scale(b.radius / f.radius);
      f.radius = b.radius;
    }
  }
  for (auto it = eaten.rbegin(); it != eaten.rend(); ++it) fruits.erase(fruits.begin() + long(*it));
  return eaten;
}

// Position and velocity of the centre of mass; the radius stays the nominal (bitten) one, so
// flies and biting see a steady size while the fruit squashes.
void SoftFruits::updateStandIns(Scene& scene) const {
  for (const Fruit& f : fruits) {
    Body& b = scene.bodies[f.body];
    b.position = f.mesh.centreOfMass();
    b.velocity = f.mesh.momentum() / f.mesh.totalMass();
    b.mass = f.mesh.totalMass();
    b.radius = f.radius;
  }
}

std::vector<DeformableBody*> SoftFruits::meshes() {
  std::vector<DeformableBody*> all;
  for (Fruit& f : fruits) all.push_back(&f.mesh);
  return all;
}
}
