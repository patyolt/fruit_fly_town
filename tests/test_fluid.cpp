#include "check.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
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

  // 5. The fluid is not coupled to the rigid-body scene yet and must say so.
  {
    fft::Scene scene;
    bool threw = false;
    try {
      fft::FluidSolver{}.step(scene, 0.01);
    } catch (...) {
      threw = true;
    }
    require(threw, "Rigid-scene coupling must fail loudly until implemented");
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
}
