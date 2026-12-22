// Two-way coupling of the PBF fluid with rigid spheres. Every check prints the measured value,
// so the output doubles as the evaluation (density error, buoyancy, momentum, equilibrium).
#include "check.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
#include <cstdio>
#include <memory>

using fft::Vec3;
using Device = fft::FluidSolver::Device;

namespace {
constexpr double kDt = 1.0 / 240, kRadius = 0.15, kFloorTop = 0.15, kWaterTop = 0.55;
const double kVolume = 4.0 / 3 * M_PI * kRadius * kRadius * kRadius;

fft::Body sphere(const Vec3& position, double density, bool fixed = false) {
  fft::Body b;
  b.id = "ball";
  b.shape = "sphere";
  b.radius = kRadius;
  b.mass = density * kVolume;
  b.position = position;
  b.fixed = fixed;
  b.restitution = 0;
  return b;
}

// Basin with a 0.8 m x 0.8 m inner area (|x|, |y| < 0.4), floor top at 0.15 m, walls at
// least 0.15 m above the water (0.7 m by default), filled to waterTop, leaving out the
// space the bodies take.
void fillPool(fft::FluidSolver& s, const std::vector<fft::Body>& bodies, double waterTop = kWaterTop) {
  double wallTop = std::max(0.7, waterTop + 0.15);
  s.setGround(0);
  s.addSolid({{-0.55, -0.55, 0}, {0.55, 0.55, kFloorTop}});
  s.addSolid({{-0.55, -0.55, kFloorTop}, {-0.4, 0.55, wallTop}});
  s.addSolid({{0.4, -0.55, kFloorTop}, {0.55, 0.55, wallTop}});
  s.addSolid({{-0.4, -0.55, kFloorTop}, {0.4, -0.4, wallTop}});
  s.addSolid({{-0.4, 0.4, kFloorTop}, {0.4, 0.55, wallTop}});
  double sp = s.particleSpacing();
  for (double x = -0.4 + sp / 2; x < 0.4; x += sp)
    for (double y = -0.4 + sp / 2; y < 0.4; y += sp)
      for (double z = kFloorTop + sp / 2; z < waterTop; z += sp) {
        bool free = true;
        for (const auto& b : bodies) {
          if (b.shape == "box") {
            Vec3 q = b.rotation.conjugate() * (Vec3(x, y, z) - b.position);
            free &= ((q.cwiseAbs() - b.size / 2).array() > sp / 2).any();
          } else {
            free &= (Vec3(x, y, z) - b.position).norm() > b.radius + sp / 2;
          }
        }
        if (free) s.addParticle({x, y, z});
      }
  for (const auto& b : bodies) s.addBody(b);
}

// One coupled step: rigid bodies first (gravity, integration, ground, sphere pairs), then the
// water, which corrects the bodies.
void coupledStep(fft::FluidSolver& s, fft::Scene& scene) {
  fft::RigidBodySolver{}.step(scene, kDt);
  s.step(kDt, scene.gravity, scene.bodies);
}

fft::Scene sceneWith(const std::vector<fft::Body>& bodies, const Vec3& gravity = {0, 0, -9.81}) {
  fft::Scene scene;
  scene.gravity = gravity;
  scene.ground_z = 0;
  scene.bodies = bodies;
  return scene;
}

// Height of the free surface away from the bodies: highest water particle plus half a spacing.
double surfaceHeight(const fft::FluidSolver& s, const Vec3& avoid) {
  double top = -1e9;
  for (size_t i = 0; i < s.size(); ++i) {
    const Vec3& p = s.positions()[i];
    if ((p - avoid).head<2>().norm() > 0.3) top = std::max(top, p.z());
  }
  return top + s.particleSpacing() / 2;
}

void sampling() {
  // 1. Body particles stand in for the missing water: water touching a sphere inside a block
  //    of lattice water has about the rest density.
  fft::FluidMaterial m;
  m.iterations = 1;
  fft::FluidSolver s(m);
  fft::Body ball = sphere(Vec3::Zero(), 1000, true);
  double sp = s.particleSpacing();
  for (int i = -10; i <= 10; ++i)
    for (int j = -10; j <= 10; ++j)
      for (int k = -10; k <= 10; ++k) {
        Vec3 point = sp * Vec3(i, j, k);
        if (point.norm() > kRadius + sp / 2) s.addParticle(point);
      }
  s.addBody(ball);
  std::vector<fft::Body> bodies = {ball};
  s.step(1e-6, Vec3::Zero(), bodies);
  double sum = 0, worst = 0;
  int count = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    if (s.positions()[i].norm() > kRadius + 1.5 * sp) continue;  // first layer around the sphere
    double error = s.densities()[i] / m.rest_density - 1;
    sum += error;
    worst = std::max(worst, std::abs(error));
    ++count;
  }
  std::printf("sampling: %d particles touch the sphere, density error mean %+.2f%%, worst %.2f%%\n", count,
              100 * sum / count, 100 * worst);
  require(std::abs(sum / count) < 0.05, "Water touching a sphere must have about the rest density");
}

void archimedes() {
  // 2. A sphere held in place in a settled pool, 0.1 m of water above and below it, feels the
  //    water's buoyancy rho g V.
  fft::Body ball = sphere({0, 0, 0.4}, 1000, true);
  fft::FluidSolver s;
  fillPool(s, {ball}, 0.65);
  fft::Scene scene = sceneWith({ball});
  Vec3 mean = Vec3::Zero();
  int steps = 480, averaged = 120;
  for (int n = 0; n < steps; ++n) {
    coupledStep(s, scene);
    if (n >= steps - averaged) mean += s.bodyForce(0) / averaged;
  }
  double expected = 1000 * 9.81 * kVolume;
  std::printf("archimedes: water force on held sphere %.1f N up (rho g V = %.1f N, %+.1f%%), sideways %.2f N\n",
              mean.z(), expected, 100 * (mean.z() / expected - 1), mean.head<2>().norm());
  // Body particles stand in for the missing water: the water touching the sphere has about
  // the same density as the water at the same depth elsewhere in the pool.
  double sp = s.particleSpacing(), near = 0, far = 0;
  int nearCount = 0, farCount = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    const Vec3& p = s.positions()[i];
    double error = s.densities()[i] / 1000 - 1;
    if ((p - ball.position).norm() < kRadius + 1.5 * sp) near += error, ++nearCount;
    else if (std::abs(p.z() - ball.position.z()) < kRadius && std::abs(p.x()) > 0.25 && std::abs(p.x()) < 0.3) far += error, ++farCount;
  }
  near /= nearCount;
  far /= farCount;
  std::printf("sampling: %d particles touch the sphere, density error %+.2f%% (same depth away from it: %+.2f%%)\n",
              nearCount, 100 * near, 100 * far);
  require(std::abs(mean.z() / expected - 1) < 0.15, "Buoyancy on a held sphere must be within 15% of rho g V");
  require(std::abs(near - far) < 0.05, "Water touching a sphere must have about the density of the water around it");
  require(scene.bodies[0].position == ball.position, "A fixed sphere must not move");
}

// The GPU when there is one (these runs are long), otherwise the CPU.
Device fastest() { return fft::FluidSolver::gpuAvailable() ? Device::Gpu : Device::Cpu; }

void hydrostaticDepths() {
  // 2b. Hydrostatic equilibrium: the same sphere held fully submerged at three depths in a
  //     0.9 m deep pool. Pressure grows with depth on both its top and its bottom, so the net
  //     force must stay rho g V at every depth (not only at one depth by accident). Between
  //     the shallowest and the deepest position the force on each half of the sphere changes
  //     by rho g 0.3 m pi R^2, about 150% of rho g V, so a spread of a few percent means the
  //     pressure gradient is right to a few percent. Each position keeps >= 0.15 m (three
  //     spacings) of water above and below: thinner layers (two particles) between sphere
  //     and floor or surface carry ~5-10% less force at 4 iterations.
  const double waterTop = 1.05;
  double expected = 1000 * 9.81 * kVolume, lowest = 1e9, highest = -1e9;
  for (double centre : {0.45, 0.60, 0.75}) {
    fft::Body ball = sphere({0, 0, centre}, 1000, true);
    fft::FluidSolver s({}, fastest());
    fillPool(s, {ball}, waterTop);
    fft::Scene scene = sceneWith({ball});
    double mean = 0;
    int steps = 600, averaged = 240;  // settle 1.5 s, average over 1 s
    for (int n = 0; n < steps; ++n) {
      coupledStep(s, scene);
      if (n >= steps - averaged) mean += s.bodyForce(0).z() / averaged;
    }
    double depth = waterTop - centre;
    std::printf("hydrostatic: centre %.2f m (%.2f m under the surface): water force %.1f N (%+.1f%% of rho g V)\n",
                centre, depth, mean, 100 * (mean / expected - 1));
    require(std::abs(mean / expected - 1) < 0.10, "Buoyancy at every depth must be within 10% of rho g V");
    lowest = std::min(lowest, mean);
    highest = std::max(highest, mean);
  }
  std::printf("hydrostatic: spread over the depths %.1f N (%.1f%% of rho g V)\n", highest - lowest,
              100 * (highest - lowest) / expected);
  require(highest - lowest < 0.08 * expected, "Buoyancy must not depend on depth (spread < 8% of rho g V)");
}

// Volume of a sphere of radius r below a plane `depth` above its lowest point.
double capVolume(double r, double depth) {
  depth = std::clamp(depth, 0.0, 2 * r);
  return M_PI * depth * depth * (3 * r - depth) / 3;
}

void transient() {
  // 5b. A floating sphere (half the water's density) pushed 5 cm below its equilibrium:
  //     (a) held there, the water pushes up by about the weight of the extra displaced water;
  //     (b) released, it springs back, overshoots and oscillates with shrinking amplitude.
  fft::FluidSolver s({}, fastest());
  fft::Body ball = sphere({0, 0, kWaterTop}, 500);
  fillPool(s, {ball});
  fft::Scene scene = sceneWith({ball});
  fft::Body& b = scene.bodies[0];
  for (int n = 0; n < 720; ++n) coupledStep(s, scene);  // settle (3 s)
  double rest = b.position.z(), push = 0.05, g = 9.81;

  b.fixed = true;  // (a) hold it lower
  b.position.z() = rest - push;
  b.velocity.setZero();
  double held = 0;
  for (int n = 0; n < 240; ++n) {
    coupledStep(s, scene);
    if (n >= 180) held += s.bodyForce(0).z() / 60;
  }
  double extra = held - b.mass * g;
  double expected = 1000 * g * (capVolume(kRadius, kRadius + push) - capVolume(kRadius, kRadius));
  std::printf("transient: rest height %.3f m; held %.0f cm lower the water pushes %.1f N more than the weight "
              "(rho g dV = %.1f N, %+.0f%%)\n", rest, 100 * push, extra, expected, 100 * (extra / expected - 1));
  require(std::abs(extra / expected - 1) < 0.2, "Restoring force must be within 20% of rho g dV");

  b.fixed = false;  // (b) release and record the height
  std::vector<double> z;
  for (int n = 0; n < 480; ++n) {
    coupledStep(s, scene);
    z.push_back(b.position.z() - rest);
  }
  std::vector<std::pair<double, double>> peaks;  // (time, height) of the local maxima above rest
  for (size_t n = 1; n + 1 < z.size(); ++n)
    if (z[n] > 0 && z[n] >= z[n - 1] && z[n] > z[n + 1]) peaks.push_back({(n + 1) * kDt, z[n]});
  double lowest = *std::min_element(z.begin(), z.end());
  std::printf("transient: released from %+.3f m: %zu peaks above rest", -push, peaks.size());
  for (const auto& [t, height] : peaks) std::printf("  [t %.2f s: %+.3f m]", t, height);
  std::printf(", lowest after release %+.3f m\n", lowest);
  require(peaks.size() >= 2, "Released sphere must overshoot and oscillate about its rest height");
  require(peaks[0].second < push, "The first overshoot must be smaller than the push (no energy gained)");
  require(peaks[1].second < peaks[0].second, "The oscillation must be damped (shrinking peaks)");

  double period = peaks[1].first - peaks[0].first;
  double k = 1000 * g * M_PI * kRadius * kRadius;     // waterline stiffness
  double bound = 2 * M_PI * std::sqrt(b.mass / k);  // period without added mass
  double decrement = std::log(peaks[0].second / peaks[1].second);
  double damping = decrement / std::sqrt(4 * M_PI * M_PI + decrement * decrement);
  std::printf("transient: period %.2f s (no added mass %.2f s), log decrement %.2f, damping ratio %.2f\n", period,
              bound, decrement, damping);
  require(period > bound && period < 2 * bound, "Period must lie between 2 pi sqrt(m/k) and twice that (added mass)");
}

void splash() {
  // 3. A kinematic sphere driven into the pool at 4 m/s pushes the water aside: nothing ends
  //    up inside the sphere, the water is thrown up well above the level that the displaced
  //    volume alone gives (14 l over 0.64 m^2 = 2.2 cm), and nothing explodes. At h = 0.1 m the
  //    splash is a bulge of a few centimetres, not a thin crown (too fine for this resolution).
  fft::Body ball = sphere({0, 0, 0.8}, 1000, true);
  fft::FluidSolver s;
  fillPool(s, {});
  s.addBody(ball);
  fft::Scene scene = sceneWith({ball});
  Vec3 velocity{0, 0, -4};
  double highest = 0, closest = 1e9, worstDensity = 0;
  for (int n = 0; n < 120; ++n) {
    fft::Body& b = scene.bodies[0];
    b.velocity = b.position.z() > 0.35 ? velocity : Vec3::Zero();  // drive down, then hold
    b.position += kDt * b.velocity;
    coupledStep(s, scene);
    for (size_t i = 0; i < s.size(); ++i) {
      const Vec3& p = s.positions()[i];
      require(p.allFinite(), "NaN in the splash");
      highest = std::max(highest, p.z());
      closest = std::min(closest, (p - b.position).norm());
      worstDensity = std::max(worstDensity, s.densities()[i] / 1000 - 1);
    }
  }
  std::printf("splash: highest water %.2f m (surface %.2f m), closest water to the centre %.3f m (R = %.2f m), "
              "worst compression %.1f%%\n", highest, kWaterTop, closest, kRadius, 100 * worstDensity);
  require(closest > kRadius, "Water must stay outside the kinematic sphere");
  require(highest > kWaterTop + 0.04, "A sphere driven into the pool must throw water up");
  require(worstDensity < 0.5, "Water must not be compressed by more than 50% anywhere");
}

void momentum(Device device) {
  // 4. No gravity, no walls, no viscosity: a free sphere shot into a free block of water.
  //    Whatever the sphere loses, the water gains: total momentum stays constant.
  fft::FluidMaterial m;
  m.viscosity = 0;
  fft::FluidSolver s(m, device);
  double sp = s.particleSpacing();
  for (double x = -0.2 + sp / 2; x < 0.2; x += sp)
    for (double y = -0.2 + sp / 2; y < 0.2; y += sp)
      for (double z = -0.2 + sp / 2; z < 0.2; z += sp) s.addParticle({x, y, z});
  fft::Body ball = sphere({-0.45, 0.03, 0}, 1000);
  ball.velocity = {1, 0, 0};
  s.addBody(ball);
  fft::Scene scene = sceneWith({ball}, Vec3::Zero());
  scene.ground_z = -1e9;
  auto total = [&] {
    Vec3 sum = scene.bodies[0].mass * scene.bodies[0].velocity;
    for (const Vec3& v : s.velocities()) sum += s.particleMass() * v;
    return sum;
  };
  Vec3 before = total();
  double worst = 0;
  for (int n = 0; n < 120; ++n) {
    coupledStep(s, scene);
    worst = std::max(worst, (total() - before).norm());
  }
  std::printf("momentum (%s): %.3f kg m/s at the start, largest change %.5f kg m/s (%.3f%%), sphere slowed to %.2f m/s\n",
              device == Device::Gpu ? "GPU" : "CPU", before.norm(), worst, 100 * worst / before.norm(),
              scene.bodies[0].velocity.x());
  require(worst < 0.01 * before.norm(), "Total momentum must stay within 1%");
  require(scene.bodies[0].velocity.x() < 0.95, "The water must slow the sphere down");
}

void floatAndSink(Device device) {
  // 5. Half as dense as water: floats with its centre at the surface. Twice as dense: sinks
  //    and rests on the basin floor (a collision through its body particles).
  fft::Body light = sphere({-0.2, 0, kWaterTop + 0.05}, 500);
  fft::Body heavy = sphere({0.2, 0, kWaterTop - 0.1}, 2000);
  auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
  fillPool(*s, {light, heavy});
  fft::Scene scene = sceneWith({light, heavy});
  for (int n = 0; n < 960; ++n) coupledStep(*s, scene);
  const fft::Body &l = scene.bodies[0], &h = scene.bodies[1];
  double surface = surfaceHeight(*s, Vec3::Zero());
  std::printf("float (%s): light sphere centre %.3f m, surface %.3f m (%+.3f m), speed %.3f m/s, water force %.1f N vs weight %.1f N\n",
              device == Device::Gpu ? "GPU" : "CPU", l.position.z(), surface, l.position.z() - surface,
              l.velocity.norm(), s->bodyForce(0).z(), l.mass * 9.81);
  std::printf("sink  (%s): heavy sphere centre %.3f m, floor + R = %.3f m, speed %.3f m/s\n",
              device == Device::Gpu ? "GPU" : "CPU", h.position.z(), kFloorTop + kRadius, h.velocity.norm());
  require(std::abs(l.position.z() - surface) < 0.04, "A sphere of half the water's density must float at the surface");
  require(l.velocity.norm() < 0.1, "The floating sphere must come to rest");
  require(std::abs(h.position.z() - (kFloorTop + kRadius)) < 0.02, "A dense sphere must rest on the basin floor");
  require(h.velocity.norm() < 0.1, "The sunken sphere must come to rest");
}

fft::Body box(const Vec3& position, const Vec3& size, double density, bool fixed = false) {
  fft::Body b;
  b.id = "box";
  b.shape = "box";
  b.size = size;
  b.mass = density * size.prod();
  b.position = position;
  b.fixed = fixed;
  b.restitution = 0;
  return b;
}

// Pitch of a box: angle between its local z axis and the world z axis (degrees).
double tiltDegrees(const fft::Body& b) {
  return std::acos(std::clamp((b.rotation * Vec3::UnitZ()).z(), -1.0, 1.0)) * 180 / M_PI;
}

void boxes(Device device) {
  const char* name = device == Device::Gpu ? "GPU" : "CPU";
  // 7. Boxes. A held box under water feels about rho g V; a box of half the water's density
  //    floats half under water, level; a thin plank floats too. At h = 0.1 m a box is only a
  //    few kernel radii big, so the held force depends on its size and clearance (0.24 x 0.24 x
  //    0.12 m: +31%); floating depths (scratch probe, docs/USER_GUIDE.md): h 0.1: 39% for 50%, h 0.05: 47%.
  {
    fft::Body held = box({0, 0, 0.35}, {0.3, 0.3, 0.2}, 1000, true);
    auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
    fillPool(*s, {held});
    fft::Scene scene = sceneWith({held});
    Vec3 sum = Vec3::Zero();
    int samples = 0;
    for (int n = 0; n < 360; ++n) {
      coupledStep(*s, scene);
      if (n >= 240) sum += s->bodyForce(0), ++samples;
    }
    Vec3 mean = sum / samples;
    double expected = 1000 * 9.81 * held.size.prod();
    std::printf("held box (%s): water force (%.1f, %.1f, %.1f) N, rho g V = %.1f N (%+.1f%%)\n", name, mean.x(), mean.y(),
                mean.z(), expected, 100 * (mean.z() / expected - 1));
    require(std::abs(mean.z() / expected - 1) < 0.15, "Buoyancy on a held box must be within 15% of rho g V");
    require(mean.head<2>().norm() < 0.05 * expected, "No sideways force on a centred box");
  }
  {
    fft::Body light = box({-0.15, 0, kWaterTop + 0.08}, {0.3, 0.3, 0.16}, 500);
    fft::Body plank = box({0.22, 0.1, kWaterTop + 0.05}, {0.3, 0.1, 0.03}, 600);
    auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
    fillPool(*s, {light, plank});
    fft::Scene scene = sceneWith({light, plank});
    for (int n = 0; n < 960; ++n) coupledStep(*s, scene);
    const fft::Body &l = scene.bodies[0], &p = scene.bodies[1];
    double surface = surfaceHeight(*s, Vec3::Zero());
    std::printf("float box (%s): centre %.3f m, surface %.3f m (%+.3f m, Archimedes 0), tilt %.1f deg, speed %.3f m/s\n", name,
                l.position.z(), surface, l.position.z() - surface, tiltDegrees(l), l.velocity.norm());
    std::printf("plank     (%s): centre %.3f m (%+.3f m from the surface, Archimedes %+.3f), speed %.3f m/s\n", name,
                p.position.z(), p.position.z() - surface, (0.5 - 0.6) * 0.03, p.velocity.norm());
    require(std::abs(l.position.z() - surface) < 0.04, "A box of half the water's density must float half under water");
    require(tiltDegrees(l) < 15, "A flat floating box must stay level");
    require(l.velocity.norm() < 0.1, "The floating box must come to rest");
    require(std::abs(p.position.z() - surface) < 0.04 && p.position.allFinite(), "A thin plank must float at the surface");
  }
  {
    // The coupled set can change between steps (clearRigidBodies + addBody).
    fft::Body ball = sphere({0, 0, kWaterTop + 0.05}, 500);
    auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
    fillPool(*s, {ball});
    fft::Scene scene = sceneWith({ball});
    for (int n = 0; n < 24; ++n) coupledStep(*s, scene);
    s->clearRigidBodies();
    std::vector<fft::Body> none;
    for (int n = 0; n < 12; ++n) s->step(kDt, scene.gravity, none);
    s->addBody(scene.bodies[0]);
    for (int n = 0; n < 24; ++n) coupledStep(*s, scene);
    require(s->bodyCount() == 1 && scene.bodies[0].position.allFinite(), "Bodies can be removed and added between steps");
  }
}

void gpuMatchesCpu() {
  // 6. The coupled step runs the same kernels on both devices.
  auto make = [](Device device) {
    auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
    fillPool(*s, {sphere({0, 0, kWaterTop + 0.05}, 500)});
    return s;
  };
  auto cpu = make(Device::Cpu), gpu = make(Device::Gpu);
  fft::Scene cpuScene = sceneWith({sphere({0, 0, kWaterTop + 0.05}, 500)}), gpuScene = cpuScene;
  for (int n = 0; n < 10; ++n) {
    coupledStep(*cpu, cpuScene);
    coupledStep(*gpu, gpuScene);
  }
  double largest = 0;
  for (size_t i = 0; i < cpu->size(); ++i) largest = std::max(largest, (cpu->positions()[i] - gpu->positions()[i]).norm());
  double body = (cpuScene.bodies[0].position - gpuScene.bodies[0].position).norm();
  std::printf("gpu vs cpu: water differs by %.2e m, sphere by %.2e m after 10 steps\n", largest, body);
  require(largest < 1e-4 && body < 1e-4, "GPU and CPU coupled steps differ");
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);  // measurements are printed even if a check fails
  archimedes();
  hydrostaticDepths();
  transient();
  splash();
  momentum(Device::Cpu);
  floatAndSink(Device::Cpu);
  boxes(Device::Cpu);
  if (fft::FluidSolver::gpuAvailable()) {
    momentum(Device::Gpu);
    floatAndSink(Device::Gpu);
    boxes(Device::Gpu);
    gpuMatchesCpu();
  }
}
