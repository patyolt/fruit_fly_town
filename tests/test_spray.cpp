// Validation of the spray model (FluidSolver::Spray, SprayKernels.hpp): exposed area, surface
// tension, no breakup where there should be none, breakup by air and by impacts, deposition and
// mass conservation. Prints the measured numbers; docs/USER_GUIDE.md "Spray and mist" lists them.
#include "check.hpp"
#include "fft/model/FountainEmitter.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

using fft::FluidSolver;
using fft::Vec3;

namespace {
const Vec3 kGravity(0, 0, -9.81);
const double kDt = 1.0 / 240;

std::unique_ptr<FluidSolver> makeSolver(FluidSolver::Device device = FluidSolver::Device::Cpu, double h = .1) {
  fft::FluidMaterial m;
  m.smoothing_radius = h;
  auto s = std::make_unique<FluidSolver>(m, device);
  s->spray.enabled = true;
  return s;
}

// A ball of lattice particles; returns the radius of the sphere with the same volume.
double addBall(FluidSolver& s, const Vec3& centre, double radius, const Vec3& velocity = Vec3::Zero()) {
  double sp = s.particleSpacing();
  int n = int(radius / sp) + 1, count = 0;
  for (int i = -n; i <= n; ++i)
    for (int j = -n; j <= n; ++j)
      for (int k = -n; k <= n; ++k) {
        Vec3 offset = sp * Vec3(i, j, k);
        if (offset.norm() > radius) continue;
        s.addParticle(centre + offset, velocity);
        ++count;
      }
  return std::cbrt(3 * count * sp * sp * sp / (4 * M_PI));
}

// A 0.5 m x 0.5 m basin (floor at z = 0.15) like test_fluid, filled to `depth`.
void addPool(FluidSolver& s, double depth) {
  s.setGround(0);
  s.addSolid({{-0.4, -0.4, 0}, {0.4, 0.4, 0.15}});
  s.addSolid({{-0.4, -0.4, 0.15}, {-0.25, 0.4, 0.8}});
  s.addSolid({{0.25, -0.4, 0.15}, {0.4, 0.4, 0.8}});
  s.addSolid({{-0.25, -0.4, 0.15}, {0.25, -0.25, 0.8}});
  s.addSolid({{-0.25, 0.25, 0.15}, {0.25, 0.4, 0.8}});
  double sp = s.particleSpacing();
  for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
    for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
      for (double z = 0.15 + sp / 2; z < 0.15 + depth; z += sp) s.addParticle({x, y, z});
}

double exposedArea(const FluidSolver& s) {
  double sum = 0;
  for (size_t i = 0; i < s.size(); ++i) sum += s.exposedAreas()[i];
  return sum;
}

void report(const char* what, const FluidSolver::SprayStats& st) {
  std::printf("%-34s liquid %8.4f kg (%zu)  droplets %8.5f kg (%zu)  mist %8.6f kg (%zu)  d32 %.2e m  E_b %.3e J\n", what,
              st.liquidMass, st.liquid, st.dropletMass, st.droplets, st.mistMass, st.mist, st.sauterDiameter, st.reservoir);
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  // 1. Exposed area of a ball of liquid at two resolutions: sum A_i close to 4 pi R^2.
  for (double h : {.1, .05}) {
    auto s = makeSolver(FluidSolver::Device::Cpu, h);
    double radius = addBall(*s, {0, 0, 1}, .3);
    s->step(1e-6, Vec3::Zero());
    double area = exposedArea(*s), expected = 4 * M_PI * radius * radius;
    std::printf("Ball area at h = %.2f: %.4f m^2 (4 pi R^2 = %.4f, ratio %.3f)\n", h, area, expected, area / expected);
    require(std::abs(area / expected - 1) < .2, "Exposed area of a ball must be within 20% of 4 pi R^2");
  }

  // 2. A still pool must not fragment (2 s, spray on).
  {
    auto s = makeSolver();
    addPool(*s, .2);
    double before = s->sprayStats().total();
    for (int n = 0; n < 480; ++n) s->step(kDt, kGravity);
    auto st = s->sprayStats();
    report("Still pool after 2 s:", st);
    require(st.droplets + st.mist == 0, "A still pool must not make spray");
    require(std::abs(st.total() - before) < 1e-6 * before, "A still pool must keep its mass");
  }

  // 3. A drop falling in vacuum (no air: no drag, no aerodynamic breakup) stays whole.
  {
    auto s = makeSolver();
    s->spray.airDensity = 0, s->spray.airViscosity = 0;
    addBall(*s, {0, 0, 10}, .15);
    s->spray.enabled = false;  // the lattice ball first settles into a drop (start-up transient)
    for (int n = 0; n < 120; ++n) s->step(kDt, Vec3::Zero());
    s->spray.enabled = true;
    for (int n = 0; n < 240; ++n) s->step(kDt, kGravity);
    auto st = s->sprayStats();
    report("Drop in vacuum after 1 s:", st);
    require(st.droplets + st.mist == 0, "A drop falling in vacuum must not break up");
  }

  // 4. A 4 mm drop in a uniform air stream: breaks when We_a > 12 (30 m/s: We = 60), not below
  //    (5 m/s: We = 1.7); mass is conserved and the children end near the stable size.
  for (double air : {30.0, 5.0}) {
    auto s = makeSolver();
    s->spray.airVelocity = Vec3(air, 0, 0);
    s->addFreeSlots(64);
    double d = .004, m = 998 * M_PI / 6 * d * d * d * 1000;  // a parcel of 1000 drops
    s->addParcel({0, 0, 100}, Vec3::Zero(), m, d);
    for (int n = 0; n < 60; ++n) s->step(kDt, Vec3::Zero());
    auto st = s->sprayStats();
    char label[64];
    std::snprintf(label, sizeof label, "4 mm drops in %2.0f m/s air:", air);
    report(label, st);
    require(std::abs(st.total() - m) < 1e-5 * m, "Breakup must conserve mass");
    if (air > 12) {
      require(st.sauterDiameter < .5 * d, "Supercritical drops must break up");
    } else {
      require(std::abs(st.sauterDiameter - d) < 1e-6, "Subcritical drops must not break up");
    }
  }

  // 5. A fast, stretching jet in still air forms droplets (mass conserved).
  {
    auto s = makeSolver();
    s->addFreeSlots(2000);
    if (std::getenv("FFT_NO_ETA_C")) s->spray.collisionEfficiency = 0;
    double sp = s->particleSpacing();
    for (double x = 0; x < 1; x += sp)
      for (double y = -sp; y <= sp; y += sp)
        for (double z = -sp; z <= sp; z += sp) s->addParticle({x, y, 50 + z}, {8 + 8 * x, 0, 0});
    double before = s->sprayStats().total();
    for (int n = 0; n < 48; ++n) {
      s->step(kDt, Vec3::Zero());
      if (n % 8 == 7 && std::getenv("FFT_SPRAY_DEBUG")) {
        double lo = 1e9, mean = 0, exposed = 0, impactMax = 0;
        int count = 0;
        for (size_t i = 0; i < s->size(); ++i)
          if (s->isActive(i)) {
            impactMax = std::max<double>(impactMax, s->impactSpeeds()[i]);
            double d = s->diameters()[i], f = s->exposedAreas()[i] / (M_PI * d * d);
            lo = std::min(lo, s->densities()[i]), mean += s->densities()[i], ++count, exposed = std::max(exposed, f);
          }
        std::printf("  step %d: density min %.0f mean %.0f, largest exposed fraction %.2f of %d, fastest impact %.2f m/s\n", n + 1, lo, mean / count, exposed, count, std::sqrt(impactMax));
      }
    }
    auto st = s->sprayStats();
    report("Stretched jet after 0.2 s:", st);
    require(st.droplets + st.mist > 0, "A stretched jet must form droplets");
    require(std::abs(st.total() - before) < 1e-5 * before, "The jet must keep its mass");
  }

  // 6. A jet hitting a plane splashes; 7. the splash falls back into a pool and joins it.
  for (auto device : {FluidSolver::Device::Cpu, FluidSolver::Device::Gpu}) {
    if (device == FluidSolver::Device::Gpu && !FluidSolver::gpuAvailable()) continue;
    const char* name = device == FluidSolver::Device::Cpu ? "CPU" : "GPU";
    auto s = makeSolver(device);
    addPool(*s, .1);
    s->addFreeSlots(4000);
    double before = 0;
    double sp = s->particleSpacing();
    size_t made = 0;
    for (int n = 0; n < 240; ++n) {
      if (n < 60 && n % 2 == 0)
        for (double x = -.05; x <= .05; x += sp)
          for (double y = -.05; y <= .05; y += sp) s->addParticle({x, y, .7}, {0, 0, -5});
      if (n == 59) before = s->sprayStats().total();
      s->step(kDt, kGravity);
      auto st = s->sprayStats();
      made = std::max(made, st.droplets + st.mist);
    }
    auto st = s->sprayStats();
    char label[64];
    std::snprintf(label, sizeof label, "%s jet into a pool, 1 s:", name);
    report(label, st);
    std::printf("    most parcels at once: %zu\n", made);
    require(made > 0, "A jet hitting the pool must splash");
    require(std::abs(st.total() - before) < 1e-5 * before, "Splash and deposition must conserve mass");
  }

  // 8. Parcels dropped onto a pool deposit into it; liquid mass grows by exactly their mass.
  {
    auto s = makeSolver();
    addPool(*s, .2);
    s->addFreeSlots(100);
    for (int n = 0; n < 120; ++n) s->step(kDt, kGravity);
    double liquid = s->sprayStats().liquidMass, sprayMass = 0;
    for (int k = 0; k < 20; ++k) {
      double m = .01;
      s->addParcel({-.2 + .02 * k, 0, .5}, Vec3::Zero(), m, .002);
      sprayMass += m;
    }
    for (int n = 0; n < 240; ++n) s->step(kDt, kGravity);
    auto st = s->sprayStats();
    report("Parcels returned to a pool:", st);
    require(st.droplets + st.mist == 0, "Parcels falling into a pool must join it");
    require(std::abs(st.liquidMass - liquid - sprayMass) < 1e-5 * liquid, "The pool must gain exactly the parcels' mass");
  }

  // 9. A closed fountain (drain + respawn) with spray keeps its total mass.
  {
    auto s = makeSolver();
    s->setGround(0);
    s->addSolid({{-0.4, -0.4, 0}, {-0.05, 0.4, 0.15}});
    s->addSolid({{0.05, -0.4, 0}, {0.4, 0.4, 0.15}});
    s->addSolid({{-0.4, -0.4, 0.15}, {-0.25, 0.4, 0.8}});
    s->addSolid({{0.25, -0.4, 0.15}, {0.4, 0.4, 0.8}});
    s->addSolid({{-0.25, -0.4, 0.15}, {0.25, -0.25, 0.8}});
    s->addSolid({{-0.25, 0.25, 0.15}, {0.25, 0.4, 0.8}});
    s->setDrain({{-0.05, -0.4, -1}, {0.05, 0.4, 0.1}});
    double sp = s->particleSpacing();
    for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
      for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
        for (double z = 0.15 + sp / 2; z < 0.3; z += sp) s->addParticle({x, y, z});
    s->addFreeSlots(2000);
    double before = s->sprayStats().total();
    // total() counts the water parked in the drain too
    fft::Fountain jet;
    jet.nozzle = {0, 0, .45}, jet.speed = 3, jet.radius = .05;
    fft::FountainEmitter pump(jet, sp);
    for (int n = 0; n < 480; ++n) {
      pump.update(*s, kDt);
      s->step(kDt, kGravity);
    }
    auto st = s->sprayStats();
    report("Closed fountain after 2 s:", st);
    if (std::getenv("FFT_SPRAY_DEBUG")) {
      double liquidTop = 0;
      for (size_t i = 0; i < s->size(); ++i)
        if (s->isActive(i)) liquidTop = std::max(liquidTop, s->positions()[i].z());
      int resting = 0, onWall = 0, inLiquid = 0, flying = 0;
      for (size_t i = 0; i < s->size(); ++i) {
        if (!s->isSpray(i)) continue;
        Vec3 x = s->positions()[i], v = s->velocities()[i];
        bool wall = std::abs(x.x()) > .245 || std::abs(x.y()) > .245 || x.z() < .155;
        if (v.norm() > .3) ++flying;
        else if (wall) ++onWall;
        else if (x.z() < liquidTop) ++inLiquid;
        else ++resting;
      }
      std::printf("    parcels: flying %d, at rest on walls %d, at rest inside the liquid %d, other %d (liquid top %.2f)\n", flying, onWall, inLiquid, resting, liquidTop);
    }
    require(std::abs(st.total() - before) < 1e-5 * before, "A closed fountain must keep its total mass");
  }
  // 10. Largest droplet: d_max = 3 l_c (capillary length) ~ 8 mm under gravity, none without. A 5 cm
  //     parcel splits into d_max droplets with its mass and velocity unchanged.
  {
    auto s = makeSolver();
    double dMax = s->maxDropletDiameter(9.81), lc = std::sqrt(s->spray.surfaceTension / ((1000 - s->spray.airDensity) * 9.81));
    std::printf("Largest droplet: capillary length %.2f mm, d_max %.2f mm\n", 1e3 * lc, 1e3 * dMax);
    require(std::abs(dMax - 3 * lc) < 1e-6 && dMax > 7.5e-3 && dMax < 8.7e-3, "d_max must be 3 capillary lengths (~8 mm)");
    require(s->maxDropletDiameter(0) > 1, "Without gravity there is no largest droplet");
    for (bool gravity : {true, false}) {
      auto t = makeSolver();
      t->addFreeSlots(4);
      Vec3 v(1, 0, 0);
      double m = .05;
      t->addParcel({0, 0, 100}, v, m, .05);
      t->step(kDt, gravity ? kGravity : Vec3::Zero());
      size_t i = 0;
      while (!t->isSpray(i)) ++i;
      double d = t->diameters()[i];
      require(std::abs(t->masses()[i] - m) < 1e-9, "Splitting a parcel must keep its mass");
      if (gravity) {
        require(std::abs(d - dMax) < 1e-6, "A parcel above d_max must split into d_max droplets");
        // drag only: the 1 m/s parcel loses a little speed, never gains any
        require(t->velocities()[i].x() <= v.x() + 1e-9 && t->velocities()[i].x() > .9, "Splitting must keep the momentum");
      } else
        require(std::abs(d - .05) < 1e-6, "Without gravity a parcel keeps its size");
    }
  }
  // 11. Drag of single droplets against dU/dt = -k(U) U (Schiller-Naumann, a = -(C/r)|U|U,
  //     C = 3 rho_a C_D / (8 rho_w)), integrated finely in double: speed and travelled distance,
  //     from Stokes (10 um, k dt = 15) to Newton droplets. Breakup off, no gravity.
  {
    auto rate = [](double u, double d) {
      double re = 1.2 * u * d / 1.8e-5, f = re < 1000 ? 1 + .15 * std::pow(re, .687) : .44 / 24 * re;
      return 18 * 1.8e-5 * f / (1000.0 * d * d);  // FluidMaterial rest density
    };
    for (auto [d, u0] : {std::pair{10e-6, 10.0}, {50e-6, 30.0}, {200e-6, 30.0}, {1e-3, 10.0}, {4e-3, 30.0}}) {
      auto s = makeSolver();
      s->spray.weberCritical = s->spray.splashCritical = 1e30;
      s->spray.ledger = true;
      double m = 1e-6;
      s->addParcel({0, 0, 100}, {u0, 0, 0}, m, d);
      for (int n = 0; n < 12; ++n) s->step(kDt, Vec3::Zero());  // 0.05 s
      double u = u0, x = 0, t = 0;
      while (t < 12 * kDt) {
        double h = std::min(12 * kDt - t, 1e-3 / rate(u, d)), a = rate(u, d) * u, um = u - .5 * h * a;
        x += h * um, u -= h * rate(um, d) * um, t += h;
      }
      double us = s->velocities()[0].x(), xs = s->positions()[0].x(), drop = .5 * m * (u0 * u0 - us * us);
      double work = s->sprayLedger()[fft::pbf::kDragWork], impulse = s->sprayLedger()[fft::pbf::kDragImpulse];
      std::printf("Drag %4.0f um from %2.0f m/s, 0.05 s: U %.5g (ref %.5g), x %.5g m (ref %.5g), drag work %.4g J (1/2 m dU^2 %.4g)\n",
                  d * 1e6, u0, us, u, xs, x, work, drop);
      require(std::abs(us - u) < .02 * u + 1e-4 * u0, "Droplet speed must follow the drag law");
      require(std::abs(xs - x) < .02 * x, "Droplets must travel their stopping distance");
      require(std::abs(work - drop) < 1e-3 * drop, "Drag work must be the kinetic energy taken out");
      require(std::abs(impulse - m * (us - u0)) < 1e-4 * m * u0, "Drag impulse must be the momentum taken out");
    }
    // terminal velocity of a 1 mm drop: k(U) U = g (1 - rho_a / rho_w)
    auto s = makeSolver();
    s->addParcel({0, 0, 50}, Vec3::Zero(), 1e-6, 1e-3);
    for (int n = 0; n < 480; ++n) s->step(kDt, kGravity);
    double lo = 0, hi = 20;
    for (int it = 0; it < 100; ++it) {
      double mid = .5 * (lo + hi);
      (rate(mid, 1e-3) * mid < 9.81 * (1 - 1.2 / 1000) ? lo : hi) = mid;
    }
    std::printf("Terminal velocity of 1 mm: %.4f m/s (Schiller-Naumann %.4f)\n", -s->velocities()[0].z(), lo);
    require(std::abs(-s->velocities()[0].z() - lo) < 1e-3 * lo, "A falling drop must reach its terminal velocity");
  }

  // 12. Energy: no aerodynamic breakup energy in vacuum or below We_crit; the reservoir ledger
  //     closes (every input and spending booked) in a jet hitting a pool.
  {
    auto vacuum = makeSolver();
    vacuum->spray.airDensity = vacuum->spray.airViscosity = 0, vacuum->spray.ledger = true;
    vacuum->addParcel({0, 0, 100}, {30, 0, 0}, 1e-4, 4e-3);
    auto slow = makeSolver();
    slow->spray.ledger = true;
    slow->addParcel({0, 0, 100}, {5, 0, 0}, 1e-4, 4e-3);  // We = 1.7
    for (int n = 0; n < 60; ++n) vacuum->step(kDt, Vec3::Zero()), slow->step(kDt, Vec3::Zero());
    using namespace fft::pbf;
    std::printf("Aero input: vacuum %.3g J, subcritical %.3g J (drag work %.3g J)\n", vacuum->sprayLedger()[kAeroInput],
                slow->sprayLedger()[kAeroInput], slow->sprayLedger()[kDragWork]);
    require(vacuum->sprayLedger()[kDragWork] == 0 && vacuum->sprayLedger()[kAeroInput] == 0, "No drag and no aerodynamic energy in vacuum");
    require(slow->sprayLedger()[kDragWork] > 0 && slow->sprayLedger()[kAeroInput] == 0, "Subcritical drops gather no breakup energy");

    auto s = makeSolver();
    s->spray.ledger = true;
    addPool(*s, .1);
    s->addFreeSlots(2000);
    double sp = s->particleSpacing();
    for (int n = 0; n < 120; ++n) {
      if (n < 40 && n % 2 == 0)
        for (double x = -.05; x <= .05; x += sp)
          for (double y = -.05; y <= .05; y += sp) s->addParticle({x, y, .7}, {0, 0, -8});
      s->step(kDt, kGravity);
    }
    const auto& b = s->sprayLedger();
    double in = b[kAeroInput] + b[kLiquidImpactInput] + b[kSolidImpactInput] + b[kSplashInput];
    double out = b[kRelaxed] + b[kSurfaceSpent] + b[kKineticSpent] + b[kReservoirRemoved];
    double stored = s->sprayStats().reservoir;
    std::printf("Reservoir ledger, 8 m/s jet into a pool: in %.4g J, out %.4g J, stored %.4g J\n", in, out, stored);
    require(in > 0 && std::abs(stored - (in - out)) < 1e-4 * in, "Every reservoir change must be booked");
  }
  // 13. Spray that becomes liquid on the ground must not bounce. A parcel rests a droplet radius
  //     (mm) above the ground, a liquid particle half a spacing: the rejoined particle is lifted
  //     to its contact height without a velocity. (a) a parcel rejoins on the bare ground; (b) a
  //     lone liquid particle on the ground takes deposits until it splits into two.
  for (auto device : {FluidSolver::Device::Cpu, FluidSolver::Device::Gpu}) {
    if (device == FluidSolver::Device::Gpu && !FluidSolver::gpuAvailable()) continue;
    const char* name = device == FluidSolver::Device::Gpu ? "GPU" : "CPU";
    auto rejoin = makeSolver(device);
    rejoin->setGround(0);
    rejoin->addFreeSlots(10);
    rejoin->addParcel({0, 0, .002}, Vec3::Zero(), rejoin->particleMass(), .004);
    auto split = makeSolver(device);
    split->setGround(0);
    split->addFreeSlots(100);
    split->addParticle({0, 0, split->particleSpacing() / 2});
    for (int k = 0; k < 12; ++k) split->addParcel({0, 0, .15 + .02 * k}, Vec3::Zero(), .2 * split->particleMass(), .004);
    for (auto* s : {rejoin.get(), split.get()}) {
      double contact = s->particleSpacing() / 2, rise = 0, top = 0;
      int liquid = 0;
      for (int n = 0; n < 240; ++n) {
        s->step(kDt, kGravity);
        for (size_t i = 0; i < s->size(); ++i)
          if (s->isActive(i)) rise = std::max(rise, s->velocities()[i].z()), top = std::max(top, s->positions()[i].z());
      }
      for (size_t i = 0; i < s->size(); ++i) liquid += s->isActive(i);
      std::printf("%s %s: %d liquid particles, fastest rise %.3f m/s, highest liquid %.4f m (contact %.4f m)\n", name,
                  s == rejoin.get() ? "parcel rejoining on the ground" : "lone particle splitting on the ground", liquid,
                  rise, top, contact);
      // The split halves start half a spacing apart and PBF pushes them to their rest distance
      // (~0.2 m/s); without the lift the lower half started inside the ground (4.4 m/s, rejoin 5.5).
      bool splits = s == split.get();
      require(liquid >= (splits ? 2 : 1), "The spray must have become liquid (and split)");
      require(rise < (splits ? .5 : .05), "Spray turning into liquid on the ground must not be launched upwards");
      require(top < contact + (splits ? s->particleSpacing() : 0) + .01, "Rejoined liquid must stay at its contact height");
    }
  }
  // 14. The CSF curvature is bounded by C_kappa / h (Spray::curvatureBound): (a) two particles
  //     a fraction of a spacing apart got kappa ~ 1e5 1/m and metre-per-second kicks without it;
  //     (b) a resolved ball keeps exactly the tension it has without the bound.
  for (auto device : {FluidSolver::Device::Cpu, FluidSolver::Device::Gpu}) {
    if (device == FluidSolver::Device::Gpu && !FluidSolver::gpuAvailable()) continue;
    const char* name = device == FluidSolver::Device::Gpu ? "GPU" : "CPU";
    auto vacuum = [&](double bound) {
      auto s = makeSolver(device);
      s->spray.airDensity = 0, s->spray.airViscosity = 0, s->spray.weberCritical = 1e30, s->spray.splashCritical = 1e30;
      s->spray.curvatureBound = bound;
      return s;
    };
    auto pair = vacuum(FluidSolver::Spray{}.curvatureBound);
    double sp = pair->particleSpacing(), limit = pair->spray.curvatureBound / (2 * sp);
    pair->addParticle({0, 0, 10}), pair->addParticle({.002 * sp, 0, 10});
    double kappa = 0, kick = 0;
    for (int n = 0; n < 2; ++n) {
      pair->step(kDt, Vec3::Zero());
      for (size_t i = 0; i < pair->size(); ++i) {
        auto t = pair->tensionAccelerations()[i];
        double a = std::sqrt(t.x * t.x + t.y * t.y + t.z * t.z), A = pair->exposedAreas()[i];
        kick = std::max(kick, a * kDt);
        if (A > 0) kappa = std::max(kappa, a * pair->masses()[i] / (pair->spray.surfaceTension * A));
      }
    }
    std::printf("%s close pair: kappa %.4g 1/m (bound %.4g), largest kick %.2e m/s\n", name, kappa, limit, kick);
    require(kappa <= 1.001 * limit, "The CSF curvature must stay within C_kappa / h");
    require(kick < .01, "A close pair must not be kicked apart by surface tension");

    auto bounded = vacuum(FluidSolver::Spray{}.curvatureBound), unbounded = vacuum(0);
    addBall(*bounded, {0, 0, 10}, .15), addBall(*unbounded, {0, 0, 10}, .15);
    bounded->step(kDt, Vec3::Zero()), unbounded->step(kDt, Vec3::Zero());
    double change = 0, largest = 0;
    for (size_t i = 0; i < bounded->size(); ++i) {
      auto a = bounded->tensionAccelerations()[i], b = unbounded->tensionAccelerations()[i];
      change = std::max(change, double(std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z)));
      largest = std::max(largest, double(std::abs(b.x) + std::abs(b.y) + std::abs(b.z)));
    }
    std::printf("%s resolved ball R = 0.15 m: tension changed by the bound %.2e of %.2e m/s^2\n", name, change, largest);
    require(largest > 0 && change <= 1e-6 * largest, "The bound must not change the tension of resolved liquid");
  }
  // 15. The ground and the terrain count as liquid in grad c (S1, halfSpaceColour), as the basin's
  //     wall particles do: (a) a film one particle thick on the ground, on flat terrain and on a
  //     20 degree terrain slope exposes its top face, A ~ spacing^2 per particle (the ground's part
  //     of grad c used to be dropped, so the film looked interior: A = 0); (b) the bottom layer of
  //     a slab three particles thick is interior (A = 0): a solid surface is not an interface;
  //     (c) the film's tension has no net force along the solid.
  for (auto device : {FluidSolver::Device::Cpu, FluidSolver::Device::Gpu}) {
    if (device == FluidSolver::Device::Gpu && !FluidSolver::gpuAvailable()) continue;
    const char* name = device == FluidSolver::Device::Gpu ? "GPU" : "CPU";
    for (int surface = 0; surface < 3; ++surface) {
      double angle = surface == 2 ? 20 * M_PI / 180 : 0;
      Vec3 t(std::cos(angle), 0, std::sin(angle)), n(-std::sin(angle), 0, std::cos(angle)), y(0, 1, 0);
      auto place = [&](int layers, int half) {
        auto s = makeSolver(device);
        if (surface == 0) s->setGround(0);
        else {
          const int width = 41;
          std::vector<float> heights(width * width);
          for (int j = 0; j < width; ++j)
            for (int i = 0; i < width; ++i) heights[j * width + i] = float(std::tan(angle) * (-5 + i * .25));
          s->setHeightfield(heights, width, -5, .25);
        }
        double sp = s->particleSpacing();
        for (int i = -half; i <= half; ++i)
          for (int j = -half; j <= half; ++j)
            for (int k = 0; k < layers; ++k) s->addParticle(i * sp * t + j * sp * y + (k + .5) * sp * n);
        s->step(1e-6, Vec3::Zero());
        return s;
      };
      const int half = 4;
      auto film = place(1, half), slab = place(3, half);
      double sp = film->particleSpacing(), lowest = 1e30, highest = 0, bottom = 0, sum = 0;
      Vec3 net = Vec3::Zero();
      for (size_t i = 0; i < film->size(); ++i) {
        Vec3 o = film->positions()[i];
        double m = film->masses()[i];
        auto a = film->tensionAccelerations()[i];
        Vec3 ai(a.x, a.y, a.z);
        net += m * (ai - ai.dot(n) * n), sum += m * ai.norm();
        if (std::abs(o.dot(t)) > (half - .5) * sp || std::abs(o.y()) > (half - .5) * sp) continue;  // the edges
        lowest = std::min(lowest, double(film->exposedAreas()[i])), highest = std::max(highest, double(film->exposedAreas()[i]));
      }
      for (size_t i = 0; i < slab->size(); ++i) {
        Vec3 o = slab->positions()[i];
        if (o.dot(n) < sp && std::abs(o.dot(t)) < (half - .5) * sp && std::abs(o.y()) < (half - .5) * sp)
          bottom = std::max(bottom, double(slab->exposedAreas()[i]));
      }
      double tangential = sum > 0 ? net.norm() / sum : 0;
      const char* where[] = {"ground", "flat terrain", "20 deg terrain"};
      std::printf("%s film on the %s: interior A %.3g-%.3g spacing^2, net tension along it %.2e; slab bottom layer A %.2e m^2\n", name,
                  where[surface], lowest / (sp * sp), highest / (sp * sp), tangential, bottom);
      require(lowest > .8 * sp * sp && highest < 1.2 * sp * sp, "A film on a solid must expose its top face");
      require(bottom == 0, "Liquid resting on a solid must not count the solid surface as an interface");
      require(tangential < 1e-3, "Surface tension of a film must not push it along the solid");
    }
  }
  std::printf("Spray tests passed\n");
  return 0;
}
