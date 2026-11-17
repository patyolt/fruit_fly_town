#include "fft/model/DeformableSimulation.hpp"
#include "fft/interactions/DeformableContact.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <cmath>
#include <stdexcept>
namespace fft {

DeformableSimulation::DeformableSimulation(const DeformableBody& b, double dt) : timestep(dt), body(b) {
  if (!(dt > 0)) throw std::runtime_error("DeformableSimulation: the timestep must be positive");
}

// Still water on the rest-spacing lattice, half a spacing inside the block, leaving out the
// space the deformable body takes (its bounding box grown by half a spacing).
void DeformableSimulation::addWater(const FluidScene& scene, FluidSolver::Device device) {
  water = std::make_unique<FluidSolver>(scene.material, device);
  water->tuning = scene.tuning;
  water->setGround(scene.groundZ);
  for (const auto& box : scene.solids) {
    water->addSolid(box);
    solids.push_back(box);
  }
  double s = water->particleSpacing();
  Vec3 lo, hi;
  for (int a = 0; a < 3; ++a) lo[a] = body.minCoordinate(a) - s / 2, hi[a] = body.maxCoordinate(a) + s / 2;
  for (double x = scene.waterMin.x() + s / 2; x < scene.waterMax.x(); x += s)
    for (double y = scene.waterMin.y() + s / 2; y < scene.waterMax.y(); y += s)
      for (double z = scene.waterMin.z() + s / 2; z < scene.waterMax.z(); z += s) {
        Vec3 p(x, y, z);
        if ((p.array() > lo.array()).all() && (p.array() < hi.array()).all()) continue;
        water->addParticle(p);
      }
  water->addDeformable(body);
}

void DeformableSimulation::step() {
  rigid.gravity = gravity;
  rigid.ground_z = groundZ;
  RigidBodySolver{}.step(rigid, timestep);
  DeformableContact contacts(groundZ, solids, rigid.bodies, guideRigidBodies);
  DeformableSolver{}.step(body, timestep, gravity, {}, &contacts);
  rigidContactForce = contacts.rigidImpulse() / timestep;
  staticContactForce = contacts.staticImpulse() / timestep;
  if (water) {
    std::vector<Body> none;
    water->step(timestep, gravity, none, {&body});
  }
  ++steps;
}

void DeformableSimulation::advanceTo(double t) {
  long target = std::lround(t / timestep);
  while (steps < target) step();
}
}
