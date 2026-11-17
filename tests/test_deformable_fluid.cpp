// Fluid-structure interaction of the PBF water with a deformable FEM sphere: buoyancy on a
// held sphere, floating (corotational implicit FEM and TLED) and sinking of dropped spheres
// (with the splash and the deformation the water causes), and GPU = CPU. Every check prints
// the measured value.
#include "check.hpp"
#include "fft/model/DeformableSimulation.hpp"
#include <algorithm>
#include <cstdio>

using fft::Vec3;
using Device = fft::FluidSolver::Device;

namespace {
constexpr double kRadius = .15, kDt = 1.0 / 240, kFloorTop = .15, kWaterTop = .55;

// Basin with a 0.8 m x 0.8 m inner area, floor top at 0.15 m, walls up to 0.8 m, water to 0.55 m.
fft::FluidScene pool() {
  fft::FluidScene s;
  s.timestep = kDt;
  s.solids = {{{-.55, -.55, 0}, {.55, .55, kFloorTop}},
              {{-.55, -.55, kFloorTop}, {-.4, .55, .8}},
              {{.4, -.55, kFloorTop}, {.55, .55, .8}},
              {{-.4, -.55, kFloorTop}, {.4, -.4, .8}},
              {{-.4, .4, kFloorTop}, {.4, .55, .8}}};
  s.waterMin = {-.4, -.4, kFloorTop};
  s.waterMax = {.4, .4, kWaterTop};
  return s;
}

fft::DeformableMaterial fruit(double density) {
  fft::DeformableMaterial m;
  m.density = density;
  m.youngs_modulus = 1e5;
  m.poisson_ratio = .3;
  m.damping = .005;
  return m;
}

fft::DeformableSimulation sphereInPool(double density, const Vec3& centre, Device device = Device::Cpu) {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), fruit(density));
  body.translate(centre);
  fft::DeformableSimulation sim(body, kDt);
  sim.addWater(pool(), device);
  return sim;
}

// Free surface away from the sphere: highest water particle plus half a spacing.
double surfaceHeight(const fft::FluidSolver& s, const Vec3& avoid) {
  double top = -1e9;
  for (size_t i = 0; i < s.size(); ++i) {
    const Vec3& p = s.positions()[i];
    if ((p - avoid).head<2>().norm() > .3) top = std::max(top, p.z());
  }
  return top + s.particleSpacing() / 2;
}

// The water's force on a sphere held in place (fully submerged) is the buoyancy rho g V of
// the mesh volume. The sphere is held by putting its vertices back after every water step.
double heldBuoyancy(Device device) {
  fft::DeformableSimulation sim = sphereInPool(1000, {0, 0, .35}, device);
  std::vector<Vec3> held = sim.body.x;
  Vec3 sum = Vec3::Zero();
  int samples = 0;
  for (int n = 0; n < 360; ++n) {
    std::vector<fft::Body> none;
    sim.water->step(kDt, sim.gravity, none, {&sim.body});
    if (n >= 240) sum += sim.water->deformableForce(0), ++samples;
    sim.body.x = held;
    std::fill(sim.body.v.begin(), sim.body.v.end(), Vec3::Zero());
  }
  Vec3 force = sum / samples;
  double expected = 1000 * 9.81 * sim.body.mesh().volume();
  std::printf("held sphere (%s): water force (%.1f, %.1f, %.1f) N, rho g V = %.1f N (%+.1f%%), %zu body particles\n",
              device == Device::Gpu ? "GPU" : "CPU", force.x(), force.y(), force.z(), expected,
              100 * (force.z() / expected - 1), sim.water->deformableParticles().size());
  require(std::abs(force.z() / expected - 1) < .1, "Buoyancy within 10% of rho g V");
  require(force.head<2>().norm() < .05 * expected, "No sideways force on a centred sphere");
  return force.z();
}

void buoyancy() {
  double cpu = heldBuoyancy(Device::Cpu);
  if (!fft::FluidSolver::gpuAvailable()) {
    std::printf("no GPU: skipping the GPU comparison\n");
    return;
  }
  double gpu = heldBuoyancy(Device::Gpu);
  // Same phases in float on both; the order of the neighbour sums differs, and the water's
  // small sloshing is averaged over half a second only.
  require(std::abs(gpu / cpu - 1) < .04, "GPU and CPU buoyancy agree");
}

// A light fruit (500 kg/m^3) dropped into the pool splashes, then floats about half under
// water; its deformation comes only from the water (and the impact) and is small. With TLED
// (visco-hyperelastic neo-Hookean) the same coupling moves the explicit solver's vertices.
void floating(bool tled) {
  fft::DeformableSimulation sim = sphereInPool(500, {0, 0, .9});
  if (tled) {
    fft::TledSolver::Options o;
    o.material.isochoric_relaxation = {{.3, .02}};
    sim.useTled(o);
  }
  double fastest = 0, mostSquashed = 0, rest = sim.body.extent(2);
  for (int n = 0; n < 4 * 240; ++n) {
    sim.step();
    if (n < 240)
      for (size_t i = 0; i < sim.water->size(); ++i) fastest = std::max(fastest, sim.water->velocities()[i].norm());
    mostSquashed = std::max(mostSquashed, 1 - sim.body.extent(2) / rest);
  }
  double surface = surfaceHeight(*sim.water, sim.body.centreOfMass());
  double centre = sim.body.centreOfMass().z();
  double submerged = 0;  // fraction of the mesh volume below the surface, by tet centroids
  for (size_t t = 0; t < sim.body.mesh().tets.size(); ++t) {
    Vec3 c = Vec3::Zero();
    for (int i = 0; i < 4; ++i) c += sim.body.x[sim.body.mesh().tets[t][i]] / 4;
    if (c.z() < surface) submerged += sim.body.restVolume(t);
  }
  submerged /= sim.body.mesh().volume();
  Vec3 momentum = sim.body.momentum();
  for (size_t i = 0; i < sim.water->size(); ++i) momentum += sim.water->particleMass() * sim.water->velocities()[i];
  std::printf("floating (500 kg/m^3, %s): splash up to %.2f m/s, centre %.3f m, surface %.3f m, %.0f%% submerged "
              "(Archimedes 50%%), speed %.3f m/s, most squashed %.1f%%, momentum (%.2f, %.2f, %.2f)\n",
              tled ? "TLED" : "corotational", fastest, centre, surface, 100 * submerged, sim.body.momentum().norm() / sim.body.totalMass(),
              100 * mostSquashed, momentum.x(), momentum.y(), momentum.z());
  require(fastest > 1, "Impact splashes the water");
  require(std::abs(centre - surface) < .04, "Light fruit floats with its centre near the surface");
  require(std::abs(submerged - .5) < .15, "About half the light fruit is under water");
  require(sim.body.momentum().norm() / sim.body.totalMass() < .1, "Floating fruit comes to rest");
}

// A dense fruit (1500 kg/m^3) sinks to the basin floor and comes to rest. The water under it
// is squeezed out down to a film thinner than half a particle spacing (the resolution of the
// water), which then carries it. The water pressure (about rho g depth) compresses the fruit
// by roughly p / K (bulk modulus K = E / (3 (1 - 2 nu))).
void sinking() {
  fft::DeformableSimulation sim = sphereInPool(1500, {0, 0, .9});
  double volume = sim.body.volume();
  for (int n = 0; n < 4 * 240; ++n) sim.step();
  double bottom = sim.body.minCoordinate(2), spacing = sim.water->particleSpacing();
  const auto& m = sim.body.material();
  double pressure = 1000 * 9.81 * (kWaterTop - sim.body.centreOfMass().z());
  double bulk = m.youngs_modulus / (3 * (1 - 2 * m.poisson_ratio));
  std::printf("sinking (1500 kg/m^3): lowest point %.3f m (floor %.3f m, half a spacing %.3f m), speed %.3f m/s, "
              "volume %+.1f%% (-p/K at the centre %.1f%%), water force up %.1f N, weight %.1f N\n",
              bottom, kFloorTop, spacing / 2, sim.body.momentum().norm() / sim.body.totalMass(),
              100 * (sim.body.volume() / volume - 1), -100 * pressure / bulk, sim.water->deformableForce(0).z(),
              sim.body.totalMass() * 9.81);
  require(bottom > kFloorTop - 1e-3 && bottom < kFloorTop + spacing / 2, "Dense fruit sinks to the basin floor");
  require(sim.body.momentum().norm() / sim.body.totalMass() < .05, "Sunk fruit comes to rest");
  require(sim.body.volume() < volume && sim.body.volume() > .94 * volume, "Water pressure compresses the fruit a little");
}
}  // namespace

int main() {
  buoyancy();
  floating(false);
  floating(true);
  sinking();
}
