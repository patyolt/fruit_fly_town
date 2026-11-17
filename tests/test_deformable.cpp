// Corotational FEM deformable bodies: mesh, corotation, elastic impact and recovery, a
// sustained load from a heavy rigid weight, and elastoplastic (permanent) deformation.
// Every check prints the measured value, so the output doubles as the evaluation.
#include "check.hpp"
#include "fft/model/DeformableSimulation.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include <algorithm>
#include <cstdio>

using fft::Vec3;

namespace {
constexpr double kRadius = .15, kDt = 1.0 / 240;
const Vec3 kGravity{0, 0, -9.81};

fft::DeformableMaterial elastic() {
  fft::DeformableMaterial m;
  m.density = 1000;
  m.youngs_modulus = 2e5;
  m.poisson_ratio = .3;
  m.damping = .005;
  m.friction = .5;
  return m;
}

fft::DeformableMaterial elastoplastic() {
  fft::DeformableMaterial m = elastic();
  m.yield_strength = 3e4;  // von Mises; about 15% strain in uniaxial compression
  m.hardening = 3e4;
  return m;
}

// Sphere resting on the ground at z = 0 (lowest vertex at the ground).
fft::DeformableSimulation sphereOnGround(const fft::DeformableMaterial& m, double lift = 0) {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), m);
  body.translate({0, 0, kRadius + lift});
  return fft::DeformableSimulation(body, kDt);
}

void run(fft::DeformableSimulation& sim, double seconds) {
  for (long n = std::lround(seconds / kDt); n > 0; --n) sim.step();
}

double height(const fft::DeformableBody& b) { return b.extent(2); }

void mesh() {
  fft::TetMesh mesh = fft::TetMesh::sphere(kRadius, 1, 3);
  double exact = 4.0 / 3 * M_PI * kRadius * kRadius * kRadius;
  std::printf("mesh: %zu vertices, %zu tets, %zu surface triangles, volume %.5f m^3 (ball %.5f)\n",
              mesh.vertices.size(), mesh.tets.size(), mesh.surface.size(), mesh.volume(), exact);
  require(mesh.vertices.size() == 127 && mesh.tets.size() == 560 && mesh.surface.size() == 80, "Sphere mesh size");
  require(mesh.volume() > .85 * exact && mesh.volume() < exact, "Sphere mesh volume");
  // Euler characteristic of a closed sphere surface: V - E + F = 2 with E = 3F/2 -> V = F/2 + 2.
  require(42 == mesh.surface.size() / 2 + 2, "Surface is a closed sphere");
  fft::DeformableBody body(mesh, elastic());
  require(near(body.totalMass(), 1000 * mesh.volume(), 1e-9), "Lumped masses add up to the body mass");
}

// A rotated (and moved) body has no elastic force and no strain energy: the corotational
// formulation separates rotation from deformation. A plain linear FEM would see large strains.
void corotation() {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
  Eigen::Matrix3d R = Eigen::AngleAxisd(1.3, Vec3(1, 2, 3).normalized()).toRotationMatrix();
  for (Vec3& p : body.x) p = R * p + Vec3(1, -2, .5);
  double worst = 0;
  for (const Vec3& f : fft::DeformableSolver::elasticForces(body)) worst = std::max(worst, f.norm());
  std::printf("corotation: rotated by 74 deg, largest elastic force %.2e N, energy %.2e J\n", worst, body.elasticEnergy());
  require(worst < 1e-6 && body.elasticEnergy() < 1e-12, "Rigid rotation must not create elastic forces");

  // Stretch by 1% along x: energy 1/2 E' eps^2 V with the uniaxial-strain modulus lambda + 2 mu.
  for (size_t i = 0; i < body.x.size(); ++i) body.x[i] = R * body.mesh().vertices[i];
  for (Vec3& p : body.x) p = R * Eigen::Vector3d(1.01, 1, 1).asDiagonal() * R.transpose() * p;
  const auto& m = body.material();
  double expected = .5 * (m.lameLambda() + 2 * m.lameMu()) * 1e-4 * body.mesh().volume();
  std::printf("corotation: 1%% stretch of the rotated body, energy %.4f J (expected %.4f J)\n", body.elasticEnergy(), expected);
  require(std::abs(body.elasticEnergy() / expected - 1) < .01, "Stretch energy of the rotated body");
}

// A free spinning ball (no gravity, no contacts) keeps its shape and volume.
void spinning() {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
  Vec3 omega(0, 0, 10);  // rad/s
  for (size_t i = 0; i < body.x.size(); ++i) body.v[i] = omega.cross(body.x[i]);
  double volume = body.volume();
  for (int n = 0; n < 240; ++n) fft::DeformableSolver{}.step(body, kDt, Vec3::Zero());
  double spin = 0, inertia = 0;
  for (size_t i = 0; i < body.x.size(); ++i) {
    Vec3 r = body.x[i] - body.centreOfMass();
    spin += body.masses()[i] * r.cross(body.v[i]).z();
    inertia += body.masses()[i] * r.head<2>().squaredNorm();
  }
  std::printf("spinning: after 1 s at 10 rad/s volume %+.2f%%, spin %.2f rad/s, widths %.4f %.4f %.4f m\n",
              100 * (body.volume() / volume - 1), spin / inertia, body.extent(0), body.extent(1), body.extent(2));
  require(std::abs(body.volume() / volume - 1) < .03, "Spinning ball keeps its volume");
  require(spin / inertia > 9, "Spinning ball keeps (most of) its spin");
}

// Dropped from 0.5 m: it hits the ground, compresses, bounces up, and comes to rest with
// its original shape. Energy only decreases (contacts are inelastic per vertex, damping).
void elasticRecovery() {
  fft::DeformableSimulation resting = sphereOnGround(elastic());
  run(resting, 5);
  double restHeight = height(resting.body);  // resting on the ground (sagged under its weight)
  fft::DeformableSimulation sim = sphereOnGround(elastic(), .5);
  const auto& b = sim.body;
  auto energy = [&] { return b.kineticEnergy() + b.elasticEnergy() + b.gravityEnergy(kGravity); };
  double start = energy(), most = start, previous = start, gained = 0;
  double lowestHeight = 1e9, peakAfterImpact = 0;
  bool touched = false, rising = false;
  for (int n = 0; n < 5 * 240; ++n) {
    sim.step();
    double z = b.centreOfMass().z();
    lowestHeight = std::min(lowestHeight, height(b));
    touched |= b.minCoordinate(2) < 1e-3;
    if (touched && b.momentum().z() > 0) rising = true;
    if (rising) peakAfterImpact = std::max(peakAfterImpact, z);
    double now = energy();
    most = std::max(most, now);
    gained = std::max(gained, now - previous);
    previous = now;
  }
  double compression = 1 - lowestHeight / (2 * kRadius);
  double settled = height(b) / restHeight;
  std::printf("elastic drop: compression %.1f%% of the diameter, rebound of the centre to %.3f m (dropped from %.3f m), "
              "energy %.1f J -> %.1f J (max %.1f J, largest gain in one step %.3f J), final height %.2f%% of the "
              "resting ball, plastic strain %.2g\n",
              100 * compression, peakAfterImpact, kRadius + .5, start, energy(), most, gained, 100 * settled,
              b.maxPlasticStrain());
  require(compression > .1, "Impact compresses the ball");
  require(peakAfterImpact > kRadius + .03, "Ball bounces back up");
  require(energy() < start && most < start * 1.001 && gained < .05, "Energy must not grow");
  require(std::abs(settled - 1) < .01, "Ball recovers its shape after the impact");
  require(b.maxPlasticStrain() == 0, "Elastic material must not yield");
}

// A heavy rigid weight (40 kg plate, 3x the ball's mass) dropped on the ball stays on it:
// the ball stays compressed while loaded and recovers once the weight is removed.
// Returns the {loaded, unloaded} height relative to the free ball resting on the ground.
std::pair<double, double> heavyWeight(const fft::DeformableMaterial& m, const char* name) {
  fft::DeformableSimulation sim = sphereOnGround(m);
  run(sim, 4);
  double free = height(sim.body);
  fft::Body plate;
  plate.id = "weight";
  plate.shape = "box";
  plate.size = {.5, .5, .08};
  plate.mass = 40;
  plate.restitution = 0;
  plate.position = {0, 0, sim.body.maxCoordinate(2) + .04 + .05};
  sim.rigid.bodies.push_back(plate);
  sim.guideRigidBodies = true;  // a press platen: a free board on a ball would roll off (balance board)
  run(sim, 4);
  double loaded = height(sim.body);
  const fft::Body& w = sim.rigid.bodies[0];
  double z = w.position.z(), contact = 0;
  for (int n = 0; n < 240; ++n) {
    sim.step();
    contact += sim.rigidContactForce.z() / 240;
  }
  double later = height(sim.body);
  std::printf("%s weight: loaded height %.1f%% of free (%.1f%% a second later), weight moved %.4f m in that second, "
              "mean contact force %.0f N (weight %.0f N)\n",
              name, 100 * loaded / free, 100 * later / free, w.position.z() - z, -contact, plate.mass * 9.81);
  require(loaded / free < .95, "Weight compresses the ball");
  require(std::abs(later - loaded) / free < .01, "Ball stays compressed under the sustained load");
  require(std::abs(w.position.z() - z) < .005, "Weight rests on the ball");
  require(std::abs(-contact / (plate.mass * 9.81) - 1) < .05, "Ball carries the weight");
  require(w.position.z() > plate.size.z() / 2 + .05, "Weight stays on top of the ball");
  sim.rigid.bodies.clear();  // lift the weight off
  run(sim, 4);
  double unloaded = height(sim.body);
  std::printf("%s weight removed: height %.1f%% of free, largest plastic strain %.3f\n", name, 100 * unloaded / free,
              sim.body.maxPlasticStrain());
  return {loaded / free, unloaded / free};
}

void sustainedCompression() {
  auto [loaded, unloaded] = heavyWeight(elastic(), "elastic");
  require(std::abs(unloaded - 1) < .02, "Elastic ball recovers when the weight is removed");
}

// Elastoplastic: under the same weight the ball yields, and after unloading it keeps a
// permanent flattening; the elastic part of the deformation still springs back.
void plasticDeformation() {
  auto [loaded, unloaded] = heavyWeight(elastoplastic(), "elastoplastic");
  require(unloaded < .97, "Plastic ball keeps a permanent deformation");
  require(unloaded > loaded + .01, "Plastic ball springs back partly (elastic part)");

  // Return mapping of one tet in pure shear beyond the yield stress: afterwards the von Mises
  // stress lies on the hardened yield surface sigma_y + H alpha.
  fft::TetMesh tet;
  tet.vertices = {{0, 0, 0}, {.1, 0, 0}, {0, .1, 0}, {0, 0, .1}};
  tet.tets = {{0, 1, 2, 3}};
  tet.orientAndFindSurface();
  fft::DeformableBody body(tet, elastoplastic());
  for (Vec3& p : body.x) p = Eigen::Vector3d(1.25, 1 / 1.25, 1).asDiagonal() * p;
  double before = body.vonMises(0);
  int yielded = fft::DeformableSolver::updatePlasticity(body);
  double after = body.vonMises(0), surface = body.material().yield_strength +
                                            body.material().hardening * body.equivalentPlasticStrain[0];
  std::printf("return mapping: von Mises %.0f Pa -> %.0f Pa, yield surface %.0f Pa, plastic strain %.4f\n", before,
              after, surface, body.equivalentPlasticStrain[0]);
  require(yielded == 1 && before > surface, "Tet beyond the yield stress yields");
  require(std::abs(after - surface) < 1e-6 * surface, "Stress returns to the yield surface");
  require(fft::DeformableSolver::updatePlasticity(body) == 0, "No further yielding at the same strain");
}
}  // namespace

int main() {
  mesh();
  corotation();
  spinning();
  elasticRecovery();
  sustainedCompression();
  plasticDeformation();
}
