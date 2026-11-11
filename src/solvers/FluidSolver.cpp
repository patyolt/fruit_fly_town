#include "fft/solvers/FluidSolver.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
namespace fft {

// ---------------------------------------------------------------- setup

FluidSolver::FluidSolver(FluidMaterial m) : material(m) {
  h = material.smoothing_radius;
  spacing = h / 2;
  poly6Factor = 315.0 / (64.0 * M_PI * std::pow(h, 9));
  spikyFactor = -45.0 / (M_PI * std::pow(h, 6));

  // Mass per particle: sum the kernel over a perfect lattice with the rest spacing, so a
  // particle surrounded by water on all sides has exactly the rest density.
  double kernelSum = 0;
  int reach = int(std::ceil(h / spacing));
  for (int i = -reach; i <= reach; ++i)
    for (int j = -reach; j <= reach; ++j)
      for (int k = -reach; k <= reach; ++k) kernelSum += poly6((i * i + j * j + k * k) * spacing * spacing);
  mass = material.rest_density / kernelSum;
}

void FluidSolver::addParticle(const Vec3& p, const Vec3& v) {
  position.push_back(p);
  velocity.push_back(v);
  predicted.push_back(p);
  correction.push_back(Vec3::Zero());
  lambda.push_back(0);
  density.push_back(material.rest_density);
  fluidNeighbours.emplace_back();
  boundaryNeighbours.emplace_back();
}

void FluidSolver::setParticle(size_t i, const Vec3& p, const Vec3& v) {
  position[i] = predicted[i] = p;
  velocity[i] = v;
}

void FluidSolver::addSolid(const SolidBox& box) {
  solidBoxes.push_back(box);
  rebuildBoundary();
}

// ---------------------------------------------------------------- kernels

// Poly6 kernel W(r) = 315 / (64 pi h^9) (h^2 - r^2)^3, used for densities.
double FluidSolver::poly6(double r2) const {
  if (r2 >= h * h) return 0;
  double d = h * h - r2;
  return poly6Factor * d * d * d;
}

// Gradient of the spiky kernel, -45 / (pi h^6) (h - r)^2 d/|d|, used for constraint gradients.
Vec3 FluidSolver::spikyGradient(const Vec3& d) const {
  double r = d.norm();
  if (r >= h || r < 1e-12) return Vec3::Zero();
  return spikyFactor * (h - r) * (h - r) / r * d;
}

// s_corr = -k (W(r) / W(delta q))^n: a small repulsion that keeps surface particles from
// clumping together (tensile instability), Macklin & Mueller section 4.
double FluidSolver::artificialPressure(double r2) const {
  double dq = tuning.tensileDistance * h;
  double ratio = poly6(r2) / poly6(dq * dq);
  double power = 1;
  for (int n = 0; n < tuning.tensileExponent; ++n) power *= ratio;  // ratio^n, faster than std::pow
  return -tuning.tensileStrength * power;
}

// ---------------------------------------------------------------- spatial hash

// Grid cell of a point packed into one integer: 21 bits per axis (about +-1 million cells).
FluidSolver::CellKey FluidSolver::cellKey(const Vec3& p) const {
  const CellKey offset = 1 << 20;
  CellKey x = CellKey(std::floor(p.x() / h)) + offset;
  CellKey y = CellKey(std::floor(p.y() / h)) + offset;
  CellKey z = CellKey(std::floor(p.z() / h)) + offset;
  return (x << 42) | (y << 21) | z;
}

void FluidSolver::insert(Grid& grid, const Vec3& p, int index) const { grid[cellKey(p)].push_back(index); }

// Calls visit(j) for every particle j in the grid whose cell touches p's cell (3 x 3 x 3).
// Cells are h wide, so this includes every particle closer than h.
template <class F>
void FluidSolver::forEachNearby(const Grid& grid, const Vec3& p, F visit) const {
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
      for (int dz = -1; dz <= 1; ++dz) {
        auto cell = grid.find(cellKey(p + h * Vec3(dx, dy, dz)));
        if (cell == grid.end()) continue;
        for (int j : cell->second) visit(j);
      }
}

void FluidSolver::findNeighbours() {
  fluidGrid.clear();
  for (size_t i = 0; i < size(); ++i) insert(fluidGrid, predicted[i], int(i));

  #pragma omp parallel for
  for (size_t i = 0; i < size(); ++i) {
    const Vec3& p = predicted[i];
    fluidNeighbours[i].clear();
    boundaryNeighbours[i].clear();
    forEachNearby(fluidGrid, p, [&](int j) {
      if (j != int(i) && (p - predicted[j]).squaredNorm() < h * h) fluidNeighbours[i].push_back(j);
    });
    forEachNearby(boundaryGrid, p, [&](int b) {
      if ((p - boundary[b]).squaredNorm() < h * h) boundaryNeighbours[i].push_back(b);
    });
  }
}

// ---------------------------------------------------------------- PBF step

void FluidSolver::step(double dt, const Vec3& gravity) {
  if (size() == 0) return;

  // 1. Apply gravity and predict positions.
  for (size_t i = 0; i < size(); ++i) {
    velocity[i] += dt * gravity;
    predicted[i] = position[i] + dt * velocity[i];
  }

  // 2. Neighbours of the predicted positions (kept for the whole step).
  findNeighbours();

  // 3. Iteratively move the predicted positions towards rest density.
  for (int iteration = 0; iteration < material.iterations; ++iteration) {
    computeLambdas();
    computeCorrections();
    #pragma omp parallel for
    for (size_t i = 0; i < size(); ++i) {
      predicted[i] += correction[i];
      keepOutOfSolids(predicted[i]);
    }
  }

  // 4. Velocities from the corrected positions, viscosity, then commit.
  for (size_t i = 0; i < size(); ++i) velocity[i] = (predicted[i] - position[i]) / dt;
  applyViscosity();
  position = predicted;
}

// Density constraint C_i = rho_i / rho_0 - 1 and its Lagrange multiplier
// lambda_i = -C_i / (sum_k |grad_k C_i|^2 + epsilon).
void FluidSolver::computeLambdas() {
  const double rho0 = material.rest_density;
  #pragma omp parallel for
  for (size_t i = 0; i < size(); ++i) {
    const Vec3& p = predicted[i];
    double rho = mass * poly6(0);  // the particle itself
    Vec3 gradientI = Vec3::Zero();  // grad_i C_i
    double sumGradient2 = 0;        // sum over neighbours of |grad_j C_i|^2

    for (int j : fluidNeighbours[i]) {
      Vec3 d = p - predicted[j];
      rho += mass * poly6(d.squaredNorm());
      Vec3 gradientJ = mass / rho0 * spikyGradient(d);
      gradientI += gradientJ;
      sumGradient2 += gradientJ.squaredNorm();
    }
    // Wall particles count in the density and in grad_i C_i, but cannot move themselves.
    for (int b : boundaryNeighbours[i]) {
      Vec3 d = p - boundary[b];
      rho += mass * poly6(d.squaredNorm());
      gradientI += mass / rho0 * spikyGradient(d);
    }

    density[i] = rho;
    double constraint = rho / rho0 - 1;
    lambda[i] = -constraint / (sumGradient2 + gradientI.squaredNorm() + tuning.relaxation);
  }
}

// Position correction delta p_i = 1/rho_0 sum_j (lambda_i + lambda_j + s_corr) grad W(p_i - p_j).
// Wall particles have no constraint of their own, so their lambda_j is 0.
void FluidSolver::computeCorrections() {
  const double scale = mass / material.rest_density;
  #pragma omp parallel for
  for (size_t i = 0; i < size(); ++i) {
    const Vec3& p = predicted[i];
    Vec3 sum = Vec3::Zero();
    for (int j : fluidNeighbours[i]) {
      Vec3 d = p - predicted[j];
      sum += (lambda[i] + lambda[j] + artificialPressure(d.squaredNorm())) * spikyGradient(d);
    }
    for (int b : boundaryNeighbours[i]) {
      Vec3 d = p - boundary[b];
      sum += (lambda[i] + artificialPressure(d.squaredNorm())) * spikyGradient(d);
    }
    correction[i] = scale * sum;
  }
}

// XSPH viscosity: blend each velocity a little towards its neighbours' velocities.
void FluidSolver::applyViscosity() {
  std::vector<Vec3> smoothed(size());
  #pragma omp parallel for
  for (size_t i = 0; i < size(); ++i) {
    Vec3 blend = Vec3::Zero();
    for (int j : fluidNeighbours[i]) {
      double weight = mass / density[j] * poly6((predicted[i] - predicted[j]).squaredNorm());
      blend += weight * (velocity[j] - velocity[i]);
    }
    smoothed[i] = velocity[i] + material.viscosity * blend;
  }
  velocity = smoothed;
}

// Geometric non-penetration: particle centres stay half a spacing away from the ground and
// from every solid box. A particle inside a box is pushed out through the nearest face.
void FluidSolver::keepOutOfSolids(Vec3& p) const {
  const double radius = spacing / 2;
  p.z() = std::max(p.z(), groundZ + radius);

  for (const auto& box : solidBoxes) {
    Vec3 lo = box.min - Vec3::Constant(radius);
    Vec3 hi = box.max + Vec3::Constant(radius);
    bool inside = (p.array() > lo.array()).all() && (p.array() < hi.array()).all();
    if (!inside) continue;

    int axis = 0;
    double target = lo[0], smallest = 1e300;
    for (int a = 0; a < 3; ++a) {
      if (p[a] - lo[a] < smallest) smallest = p[a] - lo[a], axis = a, target = lo[a];
      if (hi[a] - p[a] < smallest) smallest = hi[a] - p[a], axis = a, target = hi[a];
    }
    p[axis] = target;
  }
}

// ---------------------------------------------------------------- boundary particles

// The walls are made of immovable water particles: a regular lattice with the rest spacing,
// offset by half a spacing so the first layer lies half a spacing inside the wall surface.
// Water touching the wall (kept half a spacing outside by keepOutOfSolids) is then exactly
// one rest spacing away from it. Only lattice points within two spacings (= h) of open space
// are kept, so every fluid particle at a wall sees wall particles in its whole kernel.
void FluidSolver::rebuildBoundary() {
  boundary.clear();
  boundaryGrid.clear();
  std::unordered_set<CellKey> added;  // lattice points already used (boxes may touch)

  for (const SolidBox& box : solidBoxes) {
    Eigen::Vector3i first = ((box.min / spacing).array() - .5).ceil().cast<int>();
    Eigen::Vector3i last = ((box.max / spacing).array() - .5).floor().cast<int>();
    for (int i = first.x(); i <= last.x(); ++i)
      for (int j = first.y(); j <= last.y(); ++j)
        for (int k = first.z(); k <= last.z(); ++k) {
          Vec3 p = spacing * (Vec3(i, j, k).array() + .5).matrix();
          if (!insideAnySolid(p) || !nearOpenSpace(p)) continue;
          if (added.insert(cellKey(p * h / spacing)).second) boundary.push_back(p);
        }
  }
  for (size_t b = 0; b < boundary.size(); ++b) insert(boundaryGrid, boundary[b], int(b));
}

bool FluidSolver::insideAnySolid(const Vec3& p) const {
  for (const SolidBox& box : solidBoxes)
    if ((p.array() > box.min.array()).all() && (p.array() < box.max.array()).all()) return true;
  return false;
}

// True if some lattice point within two spacings of p lies outside every solid.
bool FluidSolver::nearOpenSpace(const Vec3& p) const {
  for (int dx = -2; dx <= 2; ++dx)
    for (int dy = -2; dy <= 2; ++dy)
      for (int dz = -2; dz <= 2; ++dz)
        if (!insideAnySolid(p + spacing * Vec3(dx, dy, dz))) return true;
  return false;
}

// ---------------------------------------------------------------- rigid-body scene

// The fluid is not coupled to the rigid-body Scene yet; it runs in the standalone fluid app
// (fft_fluid). Fail loudly instead of producing fake physics.
void FluidSolver::step(Scene&, double) const {
  throw std::runtime_error("FluidSolver is not coupled to the rigid-body scene yet; use the fluid app fft_fluid");
}
}
