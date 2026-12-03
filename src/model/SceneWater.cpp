#include "fft/model/SceneWater.hpp"
#include <algorithm>
#include <cmath>
namespace fft {

std::vector<Body> SceneWater::basinBodies(const FluidScene& water) {
  std::vector<Body> boxes;
  for (size_t k = 0; k < water.solids.size(); ++k) {
    const SolidBox& s = water.solids[k];
    Body b;
    b.id = "basin " + std::to_string(k + 1);
    b.kind = "basin";
    b.shape = "box";
    b.fixed = true;
    b.position = (s.min + s.max) / 2;
    b.size = s.max - s.min;
    b.mass = 1;
    b.restitution = 0;
    boxes.push_back(b);
  }
  return boxes;
}

SceneWater::SceneWater(const Scene& scene, SoftFruits* fruits) : setup(*scene.water) {
  auto device = scene.water_on_gpu && FluidSolver::gpuAvailable() ? FluidSolver::Device::Gpu : FluidSolver::Device::Cpu;
  solver = std::make_unique<FluidSolver>(setup.material, device);
  solver->tuning = setup.tuning;
  solver->setGround(scene.ground_z);
  solver->removeWaterBeyond(setup.removeWaterBeyond);
  for (const auto& box : setup.solids) solver->addSolid(box);
  if (setup.hasDrain) solver->setDrain(setup.drain);

  region = setup.solids.front();
  for (const auto& s : setup.solids) region.min = region.min.cwiseMin(s.min), region.max = region.max.cwiseMax(s.max);
  double h = setup.material.smoothing_radius;
  region.min -= Vec3::Constant(h);
  region.max += Vec3(h, h, 2.0);

  // Still water on the rest lattice, leaving out what bodies and soft fruit occupy at the start.
  double s = solver->particleSpacing();
  std::vector<Body> occupied;
  for (const auto& b : scene.bodies)
    if (b.kind != "fly" && !b.removed) occupied.push_back(b);
  for (double x = setup.waterMin.x() + s / 2; x < setup.waterMax.x(); x += s)
    for (double y = setup.waterMin.y() + s / 2; y < setup.waterMax.y(); y += s)
      for (double z = setup.waterMin.z() + s / 2; z < setup.waterMax.z(); z += s) {
        Vec3 p(x, y, z);
        bool free = true;
        for (const auto& b : occupied) {
          if (b.shape == "box") {
            Vec3 q = b.rotation.conjugate() * (p - b.position);
            free &= ((q.cwiseAbs() - b.size / 2).array() > s / 2).any();
          } else {
            free &= (p - b.position).norm() > b.radius + s / 2;
          }
          if (!free) break;
        }
        if (free) solver->addParticle(p);
      }
  if (fruits)
    for (auto* mesh : fruits->meshes()) solver->addDeformable(*mesh);
  fountain = std::make_unique<FountainEmitter>(setup.fountain, s);
}

bool SceneWater::couplable(const Body& b) const {
  if (b.kind == "fly" || b.kind == "basin" || b.removed || b.soft) return false;
  Vec3 lo, hi;
  b.bounds(lo, hi);
  return (lo.array() <= region.max.array()).all() && (hi.array() >= region.min.array()).all();
}

void SceneWater::step(Scene& scene, SoftFruits* fruits, double dt) {
  // Broad phase: the bodies near the water, nearest to the basin's centre first.
  Vec3 centre = (region.min + region.max) / 2;
  std::vector<size_t> near;
  for (size_t i = 0; i < scene.bodies.size(); ++i)
    if (couplable(scene.bodies[i])) near.push_back(i);
  std::stable_sort(near.begin(), near.end(), [&](size_t a, size_t b) {
    return (scene.bodies[a].position - centre).squaredNorm() < (scene.bodies[b].position - centre).squaredNorm();
  });
  if (near.size() > size_t(pbf::kMaxBodies)) near.resize(pbf::kMaxBodies);
  std::sort(near.begin(), near.end());
  // A coupled body that changed size (a bitten fruit) gets new surface particles too.
  auto size = [&](size_t i) { return scene.bodies[i].shape == "box" ? scene.bodies[i].size.norm() : scene.bodies[i].radius; };
  bool resized = false;
  for (size_t k = 0; k < coupled.size() && near == coupled; ++k) resized |= size(coupled[k]) < .9 * coupledSize[k];
  if (near != coupled || resized) {
    solver->clearRigidBodies();
    coupledSize.clear();
    for (size_t i : near) solver->addBody(scene.bodies[i]), coupledSize.push_back(size(i));
    coupled = near;
  }

  std::vector<Body> bodies;
  for (size_t i : coupled) bodies.push_back(scene.bodies[i]);
  std::vector<DeformableBody*> meshes = fruits ? fruits->meshes() : std::vector<DeformableBody*>{};
  fountain->update(*solver, dt);
  solver->step(dt, scene.gravity, bodies, meshes);
  for (size_t k = 0; k < coupled.size(); ++k) {
    Body& b = scene.bodies[coupled[k]];
    if (b.fixed) continue;
    b.position = bodies[k].position, b.rotation = bodies[k].rotation;
    b.velocity = bodies[k].velocity, b.angular_velocity = bodies[k].angular_velocity;
  }
}
}
