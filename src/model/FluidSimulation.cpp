#include "fft/model/FluidSimulation.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <cmath>
namespace fft {

namespace {
// Fills the box [min, max] with particles on a lattice of the rest spacing, the outer
// particles half a spacing inside the box (so they touch walls at the right distance).
// The space the bodies take stays empty.
void fillBlock(FluidSolver& solver, const Vec3& min, const Vec3& max, const std::vector<Body>& bodies) {
  double s = solver.particleSpacing();
  for (double x = min.x() + s / 2; x < max.x(); x += s)
    for (double y = min.y() + s / 2; y < max.y(); y += s)
      for (double z = min.z() + s / 2; z < max.z(); z += s) {
        bool free = true;
        for (const auto& b : bodies) free &= (Vec3(x, y, z) - b.position).norm() > b.radius + s / 2;
        if (free) solver.addParticle({x, y, z});
      }
}
}  // namespace

FluidSimulation::FluidSimulation(const FluidScene& s, FluidSolver::Device device) : scene(s) {
  solver = std::make_unique<FluidSolver>(scene.material, device);
  solver->tuning = scene.tuning;
  solver->setGround(scene.groundZ);
  for (const auto& box : scene.solids) solver->addSolid(box);
  if (scene.hasDrain) solver->setDrain(scene.drain);
  solver->removeWaterBeyond(scene.removeWaterBeyond);
  fillBlock(*solver, scene.waterMin, scene.waterMax, scene.bodies);
  solver->spray = scene.spray;
  if (scene.spray.enabled) solver->addFreeSlots(scene.spraySlots >= 0 ? size_t(scene.spraySlots) : solver->size());
  for (const auto& b : scene.bodies) solver->addBody(b);
  rigid.gravity = scene.gravity;
  rigid.ground_z = scene.groundZ;
  rigid.bodies = scene.bodies;
  fountain = std::make_unique<FountainEmitter>(scene.fountain, solver->particleSpacing());
}

void FluidSimulation::step() {
  double t = time();
  for (size_t b = 0; b < rigid.bodies.size(); ++b) {
    const Kinematic& k = scene.motion[b];
    if (!k.enabled) continue;
    Body& body = rigid.bodies[b];
    body.velocity = t < k.until ? k.velocity : Vec3::Zero();
    body.position += scene.timestep * body.velocity;
  }
  rigidSolver.step(rigid, scene.timestep);
  fountain->update(*solver, scene.timestep);
  solver->step(scene.timestep, scene.gravity, rigid.bodies);
  ++steps;
}

void FluidSimulation::advanceTo(double t) {
  long target = std::lround(t / scene.timestep);
  while (steps < target) step();
}
}
