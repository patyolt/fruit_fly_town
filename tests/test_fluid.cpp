#include "check.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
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
    require(near(s.densities()[centre], m.rest_density, 1e-6 * m.rest_density), "Lattice interior must have rest density");
  }

  // 2. The hash map finds exactly the particles closer than h (compared with brute force).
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
      for (size_t j = 0; j < s.size(); ++j)
        if (j != i && (s.positions()[i] - s.positions()[j]).norm() < h) expected.push_back(int(j));
      std::vector<int> found = s.neighboursOf(i);
      std::sort(found.begin(), found.end());
      require(found == expected, "Spatial hash neighbours differ from brute force");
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

  // 4. The fluid is not coupled to the rigid-body scene yet and must say so.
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
}
