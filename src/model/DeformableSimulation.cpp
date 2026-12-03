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
  water->removeWaterBeyond(scene.removeWaterBeyond);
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

void DeformableSimulation::useTled(const TledSolver::Options& options) {
  if (tled)
    tled->setOptions(options);
  else
    tled = std::make_unique<TledSolver>(body, options);
}

void DeformableSimulation::useCorotational() { tled.reset(); }

void DeformableSimulation::step() {
  rigid.gravity = gravity;
  rigid.ground_z = groundZ;
  substeps = tled ? tled->substeps(body, timestep) : 1;
  const double h = timestep / substeps;
  Vec3 fromRigid = Vec3::Zero(), fromStatic = Vec3::Zero(), fromPlates = Vec3::Zero();
  for (int k = 0; k < substeps; ++k) {
    rigidSolver.step(rigid, h);
    for (ContactPlate& plate : plates) plate.move(h);
    DeformableContact contacts(groundZ, solids, rigid.bodies, guideRigidBodies, plates);
    if (tled)
      tled->substep(body, h, gravity, {}, &contacts);
    else
      DeformableSolver{}.step(body, h, gravity, {}, &contacts);
    fromRigid += contacts.rigidImpulse();
    fromStatic += contacts.staticImpulse();
    fromPlates += contacts.plateImpulse();
  }
  rigidContactForce = fromRigid / timestep;
  staticContactForce = fromStatic / timestep;
  plateContactForce = fromPlates / timestep;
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

double DeformableSimulation::elasticEnergy() const { return tled ? tled->strainEnergy(body) : body.elasticEnergy(); }

std::vector<double> DeformableSimulation::vonMises() const {
  if (tled) return tled->vonMises(body);
  std::vector<double> result(body.mesh().tets.size());
  for (size_t t = 0; t < result.size(); ++t) result[t] = body.vonMises(t);
  return result;
}
}
