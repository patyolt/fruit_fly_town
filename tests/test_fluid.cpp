#include "check.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
#include <cstdio>
#include <memory>
#include <random>

using fft::Vec3;

// A small basin: floor and four walls around a 0.5 m x 0.5 m pool.
void addSmallBasin(fft::FluidSolver& s) {
  s.addSolid({{-0.4, -0.4, 0}, {0.4, 0.4, 0.15}});
  s.addSolid({{-0.4, -0.4, 0.15}, {-0.25, 0.4, 0.5}});
  s.addSolid({{0.25, -0.4, 0.15}, {0.4, 0.4, 0.5}});
  s.addSolid({{-0.25, -0.4, 0.15}, {0.25, -0.25, 0.5}});
  s.addSolid({{-0.25, 0.25, 0.15}, {0.25, 0.4, 0.5}});
}

int main() {
  // 1. Mass calibration: a particle inside a full lattice has exactly the rest density.
  {
    fft::FluidMaterial m;
    m.iterations = 1;
    fft::FluidSolver s(m);
    double sp = s.particleSpacing();
    for (int i = -4; i <= 4; ++i)
      for (int j = -4; j <= 4; ++j)
        for (int k = -4; k <= 4; ++k) s.addParticle(sp * Vec3(i, j, k));
    s.step(1e-6, Vec3::Zero());
    size_t centre = (s.size() - 1) / 2;
    require(near(s.densities()[centre], m.rest_density, 1e-4 * m.rest_density), "Lattice interior must have rest density");
  }

  // 2. The sorted spatial grid finds exactly the particles closer than h (brute force check;
  //    pairs within 1e-5 m of h are skipped because the solver compares in float).
  {
    fft::FluidMaterial m;
    m.iterations = 0;  // no corrections, so the positions do not move during the step
    fft::FluidSolver s(m);
    std::mt19937 random(7);
    std::uniform_real_distribution<double> coordinate(-0.3, 0.3);
    for (int i = 0; i < 400; ++i) s.addParticle({coordinate(random), coordinate(random), coordinate(random)});
    s.step(1e-6, Vec3::Zero());
    double h = m.smoothing_radius;
    for (size_t i = 0; i < s.size(); ++i) {
      std::vector<int> expected;
      for (size_t j = 0; j < s.size(); ++j) {
        double r = (s.positions()[i] - s.positions()[j]).norm();
        if (j != i && r < h) expected.push_back(int(j));
      }
      std::vector<int> found = s.neighboursOf(i);
      std::sort(found.begin(), found.end());
      bool borderline = false;
      for (size_t j = 0; j < s.size(); ++j)
        borderline |= std::abs((s.positions()[i] - s.positions()[j]).norm() - h) < 1e-5;
      require(borderline || found == expected, "Spatial grid neighbours differ from brute force");
    }
  }

  // 3. A block of water dropped into the basin settles: no NaN, nothing inside the walls or
  //    outside the basin, density close to rest, and almost at rest after 1.5 s.
  {
    fft::FluidSolver s;
    s.setGround(0);
    addSmallBasin(s);
    double sp = s.particleSpacing();
    for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
      for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
        for (double z = 0.15 + sp / 2; z < 0.3; z += sp) s.addParticle({x, y, z});
    for (int n = 0; n < 360; ++n) s.step(1.0 / 240, {0, 0, -9.81});

    double meanDensity = 0, fastest = 0;
    for (size_t i = 0; i < s.size(); ++i) {
      const Vec3& p = s.positions()[i];
      require(p.allFinite(), "NaN in particle position");
      for (const auto& box : s.solids())
        require(!((p.array() > box.min.array()).all() && (p.array() < box.max.array()).all()), "Particle inside a wall");
      require(std::abs(p.x()) < 0.25 && std::abs(p.y()) < 0.25 && p.z() > 0.15, "Particle left the basin");
      meanDensity += s.densities()[i] / s.size();
      fastest = std::max(fastest, s.velocities()[i].norm());
    }
    require(std::abs(meanDensity / 1000 - 1) < 0.03, "Settled water is more than 3% off rest density");
    require(fastest < 0.5, "Water has not come to rest");
  }

  // 4. Drain: water over a hole in the floor falls into the drain region and is parked; the
  //    number of particles never changes, and respawn() brings parked particles back.
  {
    fft::FluidSolver s;
    s.setGround(0);
    s.addSolid({{-0.4, -0.4, 0}, {-0.05, 0.4, 0.15}});  // floor with a 0.1 m wide slot at |x| < 0.05
    s.addSolid({{0.05, -0.4, 0}, {0.4, 0.4, 0.15}});
    s.setDrain({{-0.05, -0.4, -1}, {0.05, 0.4, 0.1}});
    double sp = s.particleSpacing();
    for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
      for (double y = -0.25 + sp / 2; y < 0.25; y += sp) s.addParticle({x, y, 0.15 + sp / 2});
    size_t total = s.size();
    for (int n = 0; n < 240; ++n) s.step(1.0 / 240, {0, 0, -9.81});
    size_t active = 0;
    for (size_t i = 0; i < s.size(); ++i) active += s.isActive(i);
    require(s.size() == total, "The number of particles must never change");
    require(s.drainedCount() > 0, "Water above the drain must flow into it");
    require(active + s.drainedCount() == total, "Every particle is either simulated or in the drain");
    size_t before = s.drainedCount();
    s.respawn({{0, 0, 1}, {0.05, 0, 1}}, {0, 0, 1});
    require(s.drainedCount() == before - 2, "respawn must take particles out of the drain");
  }

  // 4b. Water on the ground: a lone particle sliding at 2 m/s decelerates at mu g (Coulomb) and
  //     stops after v^2 / (2 mu g); with mu = 0 it keeps sliding (it used to slide forever, which
  //     made the viewers' scene extents grow). On CPU and GPU.
  for (auto device : {fft::FluidSolver::Device::Cpu, fft::FluidSolver::Device::Gpu}) {
    if (device == fft::FluidSolver::Device::Gpu && !fft::FluidSolver::gpuAvailable()) continue;
    for (double mu : {0.0, 0.5}) {
      fft::FluidSolver s({}, device);
      s.setGround(0);
      s.tuning.groundFriction = mu;
      s.addParticle({0, 0, s.particleSpacing() / 2}, {2, 0, 0});
      double dt = 1.0 / 240, stopTime = -1;
      for (int n = 1; n <= 240; ++n) {
        s.step(dt, {0, 0, -9.81});
        if (stopTime < 0 && s.velocities()[0].norm() < 1e-6) stopTime = n * dt;
      }
      double x = s.positions()[0].x();
      if (mu == 0) {
        require(near(x, 2.0, 0.02) && near(s.velocities()[0].x(), 2.0, 1e-3), "Frictionless ground: the particle keeps sliding");
      } else {
        double expected = 2.0 * 2.0 / (2 * mu * 9.81), expectedStop = 2.0 / (mu * 9.81);  // 0.408 m, 0.408 s
        std::printf("ground friction mu %.1f: slid %.4f m (Coulomb %.4f), stopped at %.3f s (%.3f)\n", mu, x, expected, stopTime, expectedStop);
        require(std::abs(x - expected) < 0.01, "Ground friction: sliding distance must match Coulomb within 1 cm");
        require(std::abs(stopTime - expectedStop) < 0.02, "Ground friction: stopping time must match Coulomb");
      }
    }
  }

  // 4c. Optional removal: water farther than the set distance sideways outside the basin's
  //     outline leaves like drained water; off by default.
  {
    fft::FluidSolver s;
    s.setGround(0);
    addSmallBasin(s);  // outline x, y in [-0.4, 0.4]
    s.tuning.groundFriction = 0;
    s.addParticle({0.6, 0, 0.5}, {1, 0, 0});  // outside the basin, moving away
    s.addParticle({0, 0, 0.3});               // in the pool
    for (int n = 0; n < 24; ++n) s.step(1.0 / 240, {0, 0, -9.81});
    require(s.isActive(0) && s.drainedCount() == 0, "Removal is off by default");
    s.removeWaterBeyond(0.25);  // outline + 0.25 = 0.65: particle 0 is at ~0.7
    s.step(1.0 / 240, {0, 0, -9.81});
    require(!s.isActive(0) && s.isActive(1) && s.drainedCount() == 1, "Water beyond the distance must leave, pool water stay");
  }

  // 4d. Cohesion: the pull on thin water is cohesion * min(1, (dt / dt_ref)^p). At the reference
  //     dt (1/240 s) the automatic scaling changes nothing, bit for bit; above it the pull shrinks.
  {
    fft::FluidSolver s;
    require(s.cohesionFactor(1.0 / 240) == 1.0, "Cohesion: factor 1 at the reference timestep");
    require(near(s.cohesionFactor(1.0 / 480), 0.125, 1e-12), "Cohesion: (1/2)^3 at 480 steps/s");
    require(s.cohesionFactor(1.0 / 120) == 1.0, "Cohesion: never above 1 for larger steps");
    s.tuning.cohesion = .5;
    require(near(s.cohesionFactor(1.0 / 480), 0.0625, 1e-12), "Cohesion: the setting multiplies the automatic factor");
    s.tuning.cohesion = 1, s.tuning.cohesionExponent = 0;
    require(s.cohesionFactor(1.0 / 480) == 1.0, "Cohesion: exponent 0 is plain PBF");

    auto settle = [](double exponent) {
      fft::FluidSolver w;
      w.tuning.cohesionExponent = exponent;
      addSmallBasin(w);
      double sp = w.particleSpacing();
      for (double x = -0.2; x < 0.2; x += sp)
        for (double y = -0.2; y < 0.2; y += sp)
          for (double z = 0.2; z < 0.35; z += sp) w.addParticle({x, y, z});
      for (int n = 0; n < 60; ++n) w.step(1.0 / 240, {0, 0, -9.81});
      return w.positions();
    };
    require(settle(3) == settle(0), "Cohesion: at 240 steps/s the automatic scaling must change nothing");
  }

  // 6. GPU and CPU run the same per-particle code, so they must agree. Summation order can
  //    differ slightly, so compare after a few steps and the settled state statistically.
  //    Skipped on machines without CUDA or an NVIDIA GPU.
  if (fft::FluidSolver::gpuAvailable()) {
    auto makePool = [](fft::FluidSolver::Device device) {
      auto s = std::make_unique<fft::FluidSolver>(fft::FluidMaterial{}, device);
      s->setGround(0);
      addSmallBasin(*s);
      double sp = s->particleSpacing();
      for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
        for (double y = -0.25 + sp / 2; y < 0.25; y += sp)
          for (double z = 0.15 + sp / 2; z < 0.3; z += sp) s->addParticle({x, y, z});
      return s;
    };
    auto cpu = makePool(fft::FluidSolver::Device::Cpu);
    auto gpu = makePool(fft::FluidSolver::Device::Gpu);
    for (int n = 0; n < 10; ++n) {
      cpu->step(1.0 / 240, {0, 0, -9.81});
      gpu->step(1.0 / 240, {0, 0, -9.81});
    }
    double largest = 0;
    for (size_t i = 0; i < cpu->size(); ++i) largest = std::max(largest, (cpu->positions()[i] - gpu->positions()[i]).norm());
    require(largest < 1e-4, "GPU and CPU differ after 10 steps");

    for (int n = 0; n < 350; ++n) {
      cpu->step(1.0 / 240, {0, 0, -9.81});
      gpu->step(1.0 / 240, {0, 0, -9.81});
    }
    auto meanDensity = [](const fft::FluidSolver& s) {
      double sum = 0;
      for (size_t i = 0; i < s.size(); ++i) sum += s.densities()[i];
      return sum / s.size();
    };
    require(std::abs(meanDensity(*cpu) - meanDensity(*gpu)) < 5, "GPU and CPU settle to different densities");
  }

  // 7. The drain on the GPU: same rules as test 4 (count constant, each particle drains once,
  //    respawn brings particles back).
  if (fft::FluidSolver::gpuAvailable()) {
    fft::FluidSolver s({}, fft::FluidSolver::Device::Gpu);
    s.setGround(0);
    s.addSolid({{-0.4, -0.4, 0}, {-0.05, 0.4, 0.15}});
    s.addSolid({{0.05, -0.4, 0}, {0.4, 0.4, 0.15}});
    s.setDrain({{-0.05, -0.4, -1}, {0.05, 0.4, 0.1}});
    double sp = s.particleSpacing();
    for (double x = -0.25 + sp / 2; x < 0.25; x += sp)
      for (double y = -0.25 + sp / 2; y < 0.25; y += sp) s.addParticle({x, y, 0.15 + sp / 2});
    size_t total = s.size();
    for (int n = 0; n < 240; ++n) s.step(1.0 / 240, {0, 0, -9.81});
    size_t active = 0;
    for (size_t i = 0; i < s.size(); ++i) active += s.isActive(i);
    require(s.drainedCount() > 0, "GPU: water above the drain must flow into it");
    require(active + s.drainedCount() == total, "GPU: every particle is either simulated or in the drain once");
    size_t before = s.drainedCount();
    s.respawn({{0, 0, 1}}, {0, 0, 1});
    require(s.drainedCount() == before - 1, "GPU: respawn must take a particle out of the drain");
    s.step(1.0 / 240, {0, 0, -9.81});  // the respawned particle must be simulated on the GPU again
    active = 0;
    for (size_t i = 0; i < s.size(); ++i) active += s.isActive(i);
    require(active + s.drainedCount() == total, "GPU: count must stay constant after respawn");
  }
  // A heightfield contact has a horizontal component. A drop starting on this
  // ramp must move downhill and stay above it on either solver backend.
  // Terrain friction: frictionless water slides; with mu = 0.8 > tan(slope) = 0.5 it holds.
  for (auto device : {fft::FluidSolver::Device::Cpu, fft::FluidSolver::Device::Gpu}) {
    if (device == fft::FluidSolver::Device::Gpu && !fft::FluidSolver::gpuAvailable()) continue;
    for (double mu : {0.0, 0.8}) {
      fft::FluidSolver solver({}, device);
      solver.tuning.groundFriction = mu;
      solver.setHeightfield({0,1,0,1}, 2, 0, 2);
      solver.addParticle({1,1,.54});
      for (int i=0; i<35; ++i) solver.step(.01, {0,0,-9.81});
      const auto& p = solver.positions()[0];
      require(p.z() >= .5*p.x(), "Water must stay above the terrain slope");
      if (mu == 0) require(p.x() < .9, "Frictionless water must slide down the terrain slope");
      else require(p.x() > .97, "Water must stick on a slope gentler than its friction angle");
    }
  }

  // Drain budget: of 27 particles inside the drain, one step takes exactly the budget (5),
  // the next with budget 0 takes none, and without a limit the rest go.
  for (auto device : {fft::FluidSolver::Device::Cpu, fft::FluidSolver::Device::Gpu}) {
    if (device == fft::FluidSolver::Device::Gpu && !fft::FluidSolver::gpuAvailable()) continue;
    fft::FluidSolver solver({}, device);
    solver.setDrain({{-1, -1, -1}, {1, 1, 1}});
    for (int a = -1; a <= 1; ++a)
      for (int b = -1; b <= 1; ++b)
        for (int c = -1; c <= 1; ++c) solver.addParticle({.3 * a, .3 * b, .3 * c});
    solver.setDrainBudget(5);
    solver.step(.001, {0, 0, 0});
    require(solver.drainedCount() == 5, "The drain must take exactly its budget");
    solver.setDrainBudget(0);
    solver.step(.001, {0, 0, 0});
    require(solver.drainedCount() == 5, "A zero budget must close the drain");
    solver.setDrainBudget(-1);
    solver.step(.001, {0, 0, 0});
    require(solver.drainedCount() == 27, "Without a budget the drain takes everything inside");
  }
}
