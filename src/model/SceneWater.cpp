#include "fft/model/SceneWater.hpp"
#include "fft/model/LakeTerrain.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {
// The lake's fountains: a ~15 m centre jet and a ring of eight jets on a 13 m circle aimed
// 45 degrees up towards the centre, arcing in to land near it. The nozzles sit about 0.4 m
// below the settled lake surface (about -0.45 m); like the river heads they are fed by the
// lakebed intake.
// `scale` multiplies both speeds (the scene's "lake_jet_scale"). A smaller lake
// (terrain lake_scale s) shrinks the ring to 13 s m and slows every jet by sqrt(s): the ring
// jets still land at the centre, the centre jet rises s times as high. `ring` (the scene's
// "lake_jet_ring") scales the ring radius once more, its jets' speed by sqrt(ring) so the
// arcs still meet at the centre; `ringSpeed` ("lake_jet_ring_speed") multiplies the ring
// jets' speed only (below 1 their arcs land short of the centre, a low ring around it).
std::vector<Fountain> lakeFountains(double scale, double ring, double ringSpeed) {
  const double lake = LakeTerrain::lakeScale();
  constexpr double nozzleZ = -.85;
  std::vector<Fountain> out;
  Fountain centre;
  centre.nozzle = Vec3(0, 0, nozzleZ);
  centre.direction = Vec3::UnitZ();
  centre.speed = 17 * std::sqrt(lake) * scale;  // v^2 / 2g = 14.7 m (lake_scale 1)
  centre.radius = .5;
  out.push_back(centre);
  constexpr double pi = 3.14159265358979323846;
  for (int k = 0; k < 8; ++k) {
    double a = 2 * pi * k / 8;
    Fountain f;
    f.nozzle = Vec3(13 * lake * ring * std::cos(a), 13 * lake * ring * std::sin(a), nozzleZ);
    f.direction = Vec3(-std::cos(a), -std::sin(a), 1).normalized();
    f.speed = 11 * std::sqrt(lake * ring) * scale * ringSpeed;  // range v^2 / g = 12.3 m, apex 3.1 m (all 1)
    f.radius = .3;
    out.push_back(f);
  }
  return out;
}
}  // namespace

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

  if (scene.lakeTerrain) {
    const auto& z = LakeTerrain::heights();
    double r = LakeTerrain::radius;
    region = SolidBox{{-r,-r,*std::min_element(z.begin(),z.end())},{r,r,*std::max_element(z.begin(),z.end())}};
    int n = int(2 * r), grow = 3;
    std::vector<float> level(n * n, -INFINITY);
    for (int j = 0; j < n; ++j)
      for (int i = 0; i < n; ++i) {
        LakeTerrain::Sample w = LakeTerrain::sample(i + .5 - r, j + .5 - r);
        if (w.surface > w.bed) level[j * n + i] = float(w.surface);
      }
    wetLevel.assign(n * n, -INFINITY);
    for (int j = 0; j < n; ++j)
      for (int i = 0; i < n; ++i)
        for (int b = std::max(j - grow, 0); b <= std::min(j + grow, n - 1); ++b)
          for (int a = std::max(i - grow, 0); a <= std::min(i + grow, n - 1); ++a)
            wetLevel[j * n + i] = std::max(wetLevel[j * n + i], level[b * n + a]);
  } else region = setup.solids.front();
  for (const auto& s : setup.solids) region.min = region.min.cwiseMin(s.min), region.max = region.max.cwiseMax(s.max);
  double h = setup.material.smoothing_radius;
  region.min -= Vec3::Constant(h);
  region.max += Vec3(h, h, 2.0);

  // Still water on the rest lattice, leaving out what bodies and soft fruit occupy at the start.
  double s = solver->particleSpacing();
  std::vector<Body> occupied;
  for (const auto& b : scene.bodies)
    if (b.kind != "fly" && !b.removed) occupied.push_back(b);
  if (scene.lakeTerrain) {
    solver->setHeightfield(LakeTerrain::heights(), LakeTerrain::width, -LakeTerrain::radius, LakeTerrain::cell);
    LakeTerrain::seed(*solver);
    for (const Fountain& f : LakeTerrain::inlets()) inlets.emplace_back(f,s);
    for (const Fountain& f : lakeFountains(setup.lakeJetScale, setup.lakeJetRing, setup.lakeJetRingSpeed)) inlets.emplace_back(f,s);
  } else for (double x = setup.waterMin.x() + s / 2; x < setup.waterMax.x(); x += s)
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
  // Breakup into spray and mist, as in fft_fluid_render: free slots after the water.
  solver->spray = setup.spray;
  if (setup.spray.enabled) solver->addFreeSlots(setup.spraySlots >= 0 ? size_t(setup.spraySlots) : solver->size());
  if (fruits)
    for (auto* mesh : fruits->meshes()) solver->addDeformable(*mesh);
  fountain = std::make_unique<FountainEmitter>(setup.fountain, s);
}

bool SceneWater::couplable(const Body& b) const {
  if (b.kind == "fly" || b.kind == "basin" || b.removed || b.soft) return false;
  Vec3 lo, hi;
  b.bounds(lo, hi);
  if (!((lo.array() <= region.max.array()).all() && (hi.array() >= region.min.array()).all())) return false;
  if (wetLevel.empty()) return true;
  int n = int(2 * LakeTerrain::radius);
  int i = std::clamp(int(b.position.x() + LakeTerrain::radius), 0, n - 1), j = std::clamp(int(b.position.y() + LakeTerrain::radius), 0, n - 1);
  return lo.z() < wetLevel[j * n + i] + 1;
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
  if (inlets.empty()) fountain->update(*solver, dt);
  else {
    for (size_t i=0;i<inlets.size();++i) inlets[(nextInlet+i)%inlets.size()].update(*solver,dt);
    nextInlet = (nextInlet+1)%inlets.size();
    // The lakebed intake is a steady sink: each step it may take the heads' mean
    // discharge (credit, at most three steps' worth) while its reservoir holds less
    // than two outlet cross-sections of every head. Opening it fully only when the
    // reservoir runs low removed ~40 m^3 at once and sent pressure rings to the surface.
    size_t reserve = 0;
    double rate = 0;
    for (const auto& inlet : inlets) reserve += 2*inlet.discSize(), rate += inlet.rate();
    drainCredit = std::min(drainCredit + rate*dt, 3*rate*dt);
    double room = double(reserve) - double(solver->drainedCount());
    solver->setDrainBudget(int(std::max(0.0, std::min(drainCredit, room))));
  }
  size_t drainedBefore = solver->drainedCount();
  solver->step(dt, scene.gravity, bodies, meshes);
  drainCredit -= double(solver->drainedCount() - drainedBefore);
  for (size_t k = 0; k < coupled.size(); ++k) {
    Body& b = scene.bodies[coupled[k]];
    if (b.fixed) continue;
    b.position = bodies[k].position, b.rotation = bodies[k].rotation;
    b.velocity = bodies[k].velocity, b.angular_velocity = bodies[k].angular_velocity;
  }
}
}
