// TLED (total Lagrangian explicit dynamics, NiftySim): constitutive models, element forces,
// locking of the linear tet vs the nodal-averaged pressure tet, explicit time integration
// (central difference and explicit Newmark, critical timestep), visco-hyperelastic relaxation,
// contacts (Heinstein response forces, analytic plate), the deformable ball scenarios and GPU =
// CPU. Every check prints the measured value, so the output doubles as the evaluation.
#include "check.hpp"
#include "fft/model/DeformableSimulation.hpp"
#include "fft/solvers/TledSolver.hpp"
#include <algorithm>
#include <cstdio>
#include <random>

using fft::Vec3;
using Model = fft::HyperelasticMaterial::Model;
using Options = fft::TledSolver::Options;

namespace {
constexpr double kRadius = .15, kDt = 1.0 / 240;
const Vec3 kGravity{0, 0, -9.81};

fft::DeformableMaterial elastic(double nu = .3) {
  fft::DeformableMaterial m;
  m.density = 1000;
  m.youngs_modulus = 2e5;
  m.poisson_ratio = nu;
  m.damping = 0;       // not used by TLED
  m.mass_damping = 0;  // alpha_D
  m.friction = .5;
  return m;
}

Options options(Model model = Model::NeoHookean) {
  Options o;
  o.material.model = model;
  if (model == Model::Polynomial) o.material.c01 = 1e4, o.material.c20 = 3e3, o.material.c11 = 1e3, o.material.c02 = 500, o.material.d2 = 1e-5;
  if (model == Model::ArrudaBoyce) o.material.locking_stretch = 2;
  if (model == Model::TransverselyIsotropic) o.material.fibre_stiffness = 5e4, o.material.fibre_direction = Vec3(1, 1, 0);
  return o;
}

// Fruit-like dissipation: 30% of the shear stiffness relaxes with tau = 20 ms.
Options viscous() {
  Options o;
  o.material.isochoric_relaxation = {{.3, .02}};
  return o;
}

fft::tled::M3<double> toM3(const Eigen::Matrix3d& a) {
  fft::tled::M3<double> m;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) m(r, c) = a(r, c);
  return m;
}
Eigen::Matrix3d toEigen(const fft::tled::M3<double>& a) {
  Eigen::Matrix3d m;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) m(r, c) = a(r, c);
  return m;
}

// S = 2 dPsi/dC for every model: the first Piola-Kirchhoff stress P = F S must equal the
// finite-difference derivative dPsi/dF. At rest S = 0; at small strain the neo-Hookean model is
// linear elasticity (lambda = kappa - 2 mu / 3).
void constitutive() {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 0, 1), elastic());
  std::mt19937 random(7);
  std::uniform_real_distribution<double> u(-.25, .25);
  for (Model model : {Model::NeoHookean, Model::Polynomial, Model::ArrudaBoyce, Model::TransverselyIsotropic}) {
    Options o = options(model);
    o.material.volumetric_relaxation = {};
    fft::TledSolver solver(body, o);
    fft::tled::Material<double> m = solver.kernelMaterial(body.material());
    double worst = 0, scale = 0;
    for (int sample = 0; sample < 5; ++sample) {
      Eigen::Matrix3d F = Eigen::Matrix3d::Identity();
      for (int k = 0; k < 9; ++k) F(k / 3, k % 3) += u(random);
      fft::tled::M3<double> Siso, Svol;
      fft::tled::elasticStress(toM3(F), m, Siso, Svol);
      Eigen::Matrix3d P = F * toEigen(Siso + Svol), numeric;
      for (int k = 0; k < 9; ++k) {
        Eigen::Matrix3d plus = F, minus = F;
        double h = 1e-6;
        plus(k / 3, k % 3) += h, minus(k / 3, k % 3) -= h;
        numeric(k / 3, k % 3) = (fft::tled::strainEnergy(toM3(plus), m) - fft::tled::strainEnergy(toM3(minus), m)) / (2 * h);
      }
      worst = std::max(worst, (P - numeric).norm());
      scale = std::max(scale, P.norm());
    }
    fft::tled::M3<double> Siso, Svol;
    fft::tled::elasticStress(fft::tled::identity<double>(), m, Siso, Svol);
    double rest = toEigen(Siso + Svol).norm();
    std::printf("constitutive %s: |F S - dPsi/dF| = %.2e of |P| = %.3g Pa, stress at rest %.1e Pa\n",
                fft::HyperelasticMaterial::name(model), worst / scale, scale, rest);
    require(worst < 1e-6 * scale, "S = 2 dPsi/dC");
    require(rest < 1e-9 * scale, "No stress at rest");
  }
  // Small strain: sigma = lambda tr(eps) I + 2 mu eps.
  fft::TledSolver solver(body, options());
  fft::tled::Material<double> m = solver.kernelMaterial(body.material());
  Eigen::Matrix3d eps;
  eps << 1, .3, -.2, .3, -.5, .4, -.2, .4, .7;
  eps *= 1e-5;
  fft::tled::M3<double> Siso, Svol;
  fft::tled::elasticStress(toM3(Eigen::Matrix3d::Identity() + eps), m, Siso, Svol);
  double lambda = m.kappa - 2 * m.mu / 3;
  Eigen::Matrix3d linear = lambda * eps.trace() * Eigen::Matrix3d::Identity() + 2 * m.mu * eps;
  double error = (toEigen(Siso + Svol) - linear).norm() / linear.norm();
  std::printf("constitutive neo-Hookean at strain 1e-5: %.2e from linear elasticity\n", error);
  require(error < 1e-3, "Neo-Hookean reduces to linear elasticity at small strain");
}

// Total Lagrangian: any rigid rotation and translation gives exactly zero internal forces, for
// any rotation angle (no corotational frame needed).
void rigidMotion() {
  for (auto element : {fft::TledSolver::Element::LinearTet, fft::TledSolver::Element::AveragedPressureTet}) {
    fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
    Options o = options();
    o.element = element;
    fft::TledSolver solver(body, o);
    Eigen::Matrix3d R = Eigen::AngleAxisd(2.5, Vec3(1, -2, 3).normalized()).toRotationMatrix();
    for (Vec3& p : body.x) p = R * p + Vec3(1, -2, .5);
    double worst = 0;
    for (const Vec3& f : solver.internalForces(body)) worst = std::max(worst, f.norm());
    std::printf("rigid motion (%s): rotated by 143 deg, largest internal force %.1e N, energy %.1e J\n",
                element == fft::TledSolver::Element::LinearTet ? "linear tet" : "averaged-pressure tet", worst,
                solver.strainEnergy(body));
    require(worst < 1e-8 && solver.strainEnergy(body) < 1e-12, "Rigid motion has no internal forces");
  }
}

// Patch test: a homogeneous large deformation F of a block. Every interior node is in
// equilibrium, and sum_a f_a X_a^T = V P (P = F S, the first Piola-Kirchhoff stress).
void patchTest() {
  fft::TetMesh mesh = fft::TetMesh::box({0, 0, 0}, {.2, .1, .1}, 4, 2, 2);
  fft::DeformableBody body(mesh, elastic());
  for (auto element : {fft::TledSolver::Element::LinearTet, fft::TledSolver::Element::AveragedPressureTet}) {
    Options o = options(Model::Polynomial);
    o.element = element;
    fft::TledSolver solver(body, o);
    Eigen::Matrix3d F;
    F << 1.3, .2, 0, -.1, .9, .15, .05, 0, .8;
    for (size_t i = 0; i < body.x.size(); ++i) body.x[i] = F * mesh.vertices[i];
    std::vector<Vec3> f = solver.internalForces(body);
    double interior = 0;
    Eigen::Matrix3d moment = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < f.size(); ++i) {
      const Vec3& X = mesh.vertices[i];
      bool inside = X.x() > 1e-9 && X.x() < .2 - 1e-9 && X.y() > 1e-9 && X.y() < .1 - 1e-9 && X.z() > 1e-9 && X.z() < .1 - 1e-9;
      if (inside) interior = std::max(interior, f[i].norm());
      moment += f[i] * X.transpose();
    }
    Eigen::Matrix3d P = F * solver.secondPiola(body, 0) * mesh.volume();
    double error = (moment - P).norm() / P.norm();
    std::printf("patch test (%s): largest interior force %.1e N, |sum f X^T - V P| / |V P| = %.1e (|V P| = %.3g N m)\n",
                element == fft::TledSolver::Element::LinearTet ? "linear tet" : "averaged-pressure tet", interior, error,
                P.norm());
    require(interior < 1e-9 * P.norm() / .05, "Interior nodes are in equilibrium");
    require(error < 1e-10, "Nodal forces carry the homogeneous stress");
  }
}

// Fixed-end cantilever under gravity, quasi-static (heavy mass damping): tip deflection of the
// linear tet and the averaged-pressure tet, compressible (nu = 0.3) and nearly incompressible
// (nu = 0.49), against Euler-Bernoulli q L^4 / (8 E I). The linear tet locks: nearly
// incompressible it gets much too stiff; the averaged-pressure tet does not. E = 20 MPa keeps
// the deflection small (linear beam theory applies).
constexpr double kBeamModulus = 2e7;
double cantilever(fft::TledSolver::Element element, double nu) {
  const double L = .4, h = .1;
  fft::DeformableMaterial m = elastic(nu);
  m.youngs_modulus = kBeamModulus;
  m.mass_damping = 180;  // about critical for the first bending mode (90 rad/s)
  fft::DeformableBody body(fft::TetMesh::box({0, 0, 0}, {L, h, h}, 8, 2, 2), m);
  Options o = options();
  o.element = element;
  fft::TledSolver solver(body, o);
  for (size_t i = 0; i < body.x.size(); ++i)
    if (body.x[i].x() < 1e-9)
      for (int a = 0; a < 3; ++a) solver.fix(i, a, body.x[i][a]);
  for (int n = 0; n < 60; ++n) solver.step(body, kDt, kGravity);
  double tip = 0;
  int count = 0;
  for (size_t i = 0; i < body.x.size(); ++i)
    if (body.mesh().vertices[i].x() > L - 1e-9) tip += body.mesh().vertices[i].z() - body.x[i].z(), ++count;
  return tip / count;
}

void locking() {
  const double L = .4, h = .1, E = kBeamModulus;
  double beam = 1000 * 9.81 * h * h * std::pow(L, 4) / (8 * E * h * h * h * h / 12);
  double tet3 = cantilever(fft::TledSolver::Element::LinearTet, .3);
  double np3 = cantilever(fft::TledSolver::Element::AveragedPressureTet, .3);
  double tet49 = cantilever(fft::TledSolver::Element::LinearTet, .49);
  double np49 = cantilever(fft::TledSolver::Element::AveragedPressureTet, .49);
  std::printf("cantilever tip deflection / Euler-Bernoulli (%.3f mm): nu 0.3: linear tet %.2f, averaged-pressure tet %.2f; "
              "nu 0.49: linear tet %.2f, averaged-pressure tet %.2f\n",
              1e3 * beam, tet3 / beam, np3 / beam, tet49 / beam, np49 / beam);
  // Two tets through the thickness are stiff in bending anyway (both elements are linear); the
  // volumetric locking shows in what is left of the deflection at nu = 0.49.
  std::printf("cantilever at nu 0.49 keeps %.0f%% (linear tet) and %.0f%% (averaged-pressure tet) of the nu 0.3 deflection\n",
              100 * tet49 / tet3, 100 * np49 / np3);
  require(np3 > .6 * beam && np3 < 1.4 * beam, "Averaged-pressure tet bends about as the beam theory says");
  require(np49 > .7 * np3, "Averaged-pressure tet does not lock when nearly incompressible");
  require(tet49 < .5 * tet3 && tet49 < .5 * np49, "Linear tet locks when nearly incompressible");
}

// Undamped free vibration (no gravity, no contacts) of a stretched ball for 0.5 s: the total
// energy does not drift with both explicit integrators below the critical timestep; its
// fluctuation is the O(dt^2) error of the explicit schemes (a quarter at half the timestep).
// Far above the critical timestep the explicit step diverges.
std::pair<double, double> freeVibration(fft::TledSolver::Integrator integrator, double fraction,
                                        fft::TledSolver::Element element = fft::TledSolver::Element::LinearTet);

void timeIntegration() {
  for (auto integrator : {fft::TledSolver::Integrator::CentralDifference, fft::TledSolver::Integrator::ExplicitNewmark}) {
    auto [low, high] = freeVibration(integrator, .2);
    auto [lowFine, highFine] = freeVibration(integrator, .1);
    // The averaged-pressure tet's forces are not exactly the gradient of sum V Psi(F~) (the
    // nodal averaging is not variational), so its energy is only approximately kept.
    auto [lowNp, highNp] = freeVibration(integrator, .2, fft::TledSolver::Element::AveragedPressureTet);
    std::printf("free vibration, linear tet: energy within %+.3f%% .. %+.3f%% at 0.2x, %+.3f%% .. %+.3f%% at 0.1x the "
                "critical timestep; averaged-pressure tet %+.2f%% .. %+.2f%%\n",
                100 * (low - 1), 100 * (high - 1), 100 * (lowFine - 1), 100 * (highFine - 1), 100 * (lowNp - 1),
                100 * (highNp - 1));
    require(high < 1.002 && low > .998, "Undamped explicit dynamics keeps its energy");
    require(highFine - lowFine < .4 * (high - low), "Energy error falls with the timestep (second order)");
    require(highNp < 1.01 && lowNp > .9, "Averaged-pressure tet keeps its energy approximately");
  }
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
  fft::TledSolver solver(body, options());
  for (Vec3& p : body.x) p *= 1.01;
  bool diverged = false;
  try {
    for (int n = 0; n < 2000; ++n) solver.substep(body, 3 * solver.criticalTimestep(body), Vec3::Zero());
  } catch (const std::runtime_error&) {
    diverged = true;
  }
  std::printf("explicit step at 3x the critical timestep: %s\n", diverged ? "diverged" : "stayed stable");
  require(diverged, "The critical timestep estimate is not far too small");
}

// Smallest and largest total energy relative to the start.
std::pair<double, double> freeVibration(fft::TledSolver::Integrator integrator, double fraction,
                                        fft::TledSolver::Element element) {
  {
    fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
    Options o = options();
    o.integrator = integrator;
    o.element = element;
    fft::TledSolver solver(body, o);
    for (Vec3& p : body.x) p = Eigen::Vector3d(1.1, 1 / 1.1, 1).asDiagonal() * p;
    double start = solver.strainEnergy(body), low = start, high = start;
    double dt = fraction * solver.criticalTimestep(body);
    int steps = int(.5 / dt);
    // Energy at step n: strain energy of U_n with the velocity at step n. The central difference
    // stores half-step velocities (U_n+1 - U_n) / dt, so U'_n is the mean of the two around n;
    // explicit Newmark returns U'_n together with U_n+1.
    bool centred = integrator == fft::TledSolver::Integrator::CentralDifference;
    for (int n = 0; n < steps; ++n) {
      double strain = solver.strainEnergy(body);
      std::vector<Vec3> before = body.v;
      solver.substep(body, dt, Vec3::Zero());
      double kinetic = 0;
      for (size_t i = 0; i < body.x.size(); ++i)
        kinetic += .5 * body.masses()[i] * (centred ? Vec3((before[i] + body.v[i]) / 2) : body.v[i]).squaredNorm();
      if (n == 0) continue;  // the start velocity is not a half-step velocity
      double e = strain + kinetic;
      low = std::min(low, e), high = std::max(high, e);
    }
    std::printf("free vibration (%s, %d steps of %.2e s, critical %.2e s): energy %.4f J, between %.4f and %.4f J, "
                "momentum %.1e\n",
                integrator == fft::TledSolver::Integrator::CentralDifference ? "central difference" : "explicit Newmark",
                steps, dt, solver.criticalTimestep(body), start, low, high, body.momentum().norm());
    require(body.momentum().norm() < 1e-9, "Internal forces keep the momentum");
    return {low / start, high / start};
  }
}

// Visco-hyperelastic relaxation: a block held at a 10% stretch. The isochoric stress relaxes
// from its instantaneous value S_iso to S_iso (alpha_inf + alpha exp(-t / tau)) (eq. 31); the
// volumetric stress (no volumetric Prony term here) does not relax.
void relaxation() {
  fft::TetMesh mesh = fft::TetMesh::box({0, 0, 0}, {.1, .1, .1}, 1, 1, 1);
  fft::DeformableBody body(mesh, elastic());
  Options o = viscous();
  fft::TledSolver solver(body, o);
  for (size_t i = 0; i < body.x.size(); ++i) {
    body.x[i].x() *= 1.1;
    for (int a = 0; a < 3; ++a) solver.fix(i, a, body.x[i][a]);
  }
  fft::tled::M3<double> Siso, Svol;
  fft::tled::elasticStress(toM3(Eigen::Vector3d(1.1, 1, 1).asDiagonal().toDenseMatrix()), solver.kernelMaterial(body.material()),
                           Siso, Svol);
  const double alpha = .3, tau = .02, dt = tau / 200;
  double worst = 0;
  for (int n = 1; n <= 800; ++n) {
    solver.substep(body, dt, Vec3::Zero());
    if (n % 200) continue;
    double t = n * dt, expected = Svol(0, 0) + Siso(0, 0) * (1 - alpha + alpha * std::exp(-t / tau));
    double measured = solver.secondPiola(body, 0)(0, 0);
    worst = std::max(worst, std::abs(measured / expected - 1));
    std::printf("relaxation at t = %.0f tau: S_xx %.1f Pa, expected %.1f Pa (instantaneous %.1f Pa, of it isochoric %.1f Pa)\n",
                t / tau, measured, expected, Siso(0, 0) + Svol(0, 0), Siso(0, 0));
  }
  require(worst < .005, "Prony-series relaxation of the stress");
}

// Ball resting on the ground (z = 0) and a ball dropped from 0.5 m, with TLED.
fft::DeformableSimulation ball(const fft::DeformableMaterial& m, const Options& o, double lift = 0) {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), m);
  body.translate({0, 0, kRadius + lift});
  fft::DeformableSimulation sim(body, kDt);
  sim.useTled(o);
  return sim;
}

void run(fft::DeformableSimulation& sim, double seconds) {
  for (long n = std::lround(seconds / kDt); n > 0; --n) sim.step();
}

// Deformation without the rigid motion: RMS distance of the vertices from the best rigid fit of
// the rest mesh (Kabsch), relative to the radius. Unlike the height, it does not change when the
// (polyhedral) ball rolls.
double shapeError(const fft::DeformableBody& b) {
  const auto& rest = b.mesh().vertices;
  Vec3 c = Vec3::Zero(), c0 = Vec3::Zero();
  for (size_t i = 0; i < rest.size(); ++i) c += b.x[i] / rest.size(), c0 += rest[i] / rest.size();
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < rest.size(); ++i) H += (rest[i] - c0) * (b.x[i] - c).transpose();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
  D(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0 ? -1 : 1;
  Eigen::Matrix3d R = svd.matrixV() * D * svd.matrixU().transpose();
  double sum = 0;
  for (size_t i = 0; i < rest.size(); ++i) sum += (b.x[i] - c - R * (rest[i] - c0)).squaredNorm();
  return std::sqrt(sum / rest.size()) / kRadius;
}

// Dropped from 0.5 m (visco-hyperelastic neo-Hookean, no mass damping): impact, a strong
// bounce, recovery of the resting shape; energy never grows. The asymmetric mesh hits the
// ground slightly off-centre, so the ball ends up rocking and rolling (nothing damps rolling),
// hence the shape is measured without the rigid motion.
void elasticRecovery() {
  fft::DeformableSimulation resting = ball(elastic(), viscous());
  run(resting, 5);
  double restError = shapeError(resting.body);
  fft::DeformableSimulation sim = ball(elastic(), viscous(), .5);
  const auto& b = sim.body;
  auto energy = [&] { return b.kineticEnergy() + sim.elasticEnergy() + b.gravityEnergy(kGravity); };
  double start = energy(), most = start, lowest = 1e9, peak = 0, worstError = 0;
  bool touched = false, rising = false;
  for (int n = 0; n < 5 * 240; ++n) {
    sim.step();
    lowest = std::min(lowest, b.extent(2));
    worstError = std::max(worstError, shapeError(b));
    touched |= b.minCoordinate(2) < 1e-3;
    if (touched && b.momentum().z() > 0) rising = true;
    if (rising) peak = std::max(peak, b.centreOfMass().z());
    most = std::max(most, energy());
  }
  double finalError = shapeError(b);
  std::printf("TLED drop: %d substeps per step, compression %.1f%%, rebound of the centre to %.3f m, energy %.2f J -> %.2f J "
              "(max %.2f J); shape error (RMS from the rigidly fitted rest shape) %.2f%% of the radius at rest on the "
              "ground, %.2f%% at most, %.2f%% after 5 s; the ball then rolls at %.2f m/s\n",
              sim.substeps, 100 * (1 - lowest / (2 * kRadius)), peak, start, energy(), most, 100 * restError,
              100 * worstError, 100 * finalError, b.momentum().norm() / b.totalMass());
  require(lowest < .9 * 2 * kRadius, "Impact compresses the ball");
  require(peak > kRadius + .03, "Ball bounces back up");
  require(most < start * 1.001 && energy() < start, "Energy must not grow");
  require(std::abs(finalError - restError) < .005 && worstError > 4 * restError, "Ball recovers its shape after the impact");
}

// A 40 kg weight on a press guide: sustained compression while loaded, recovery afterwards.
// Also checks that the contact forces between the weight and the ball balance its weight.
void sustainedCompression() {
  fft::DeformableSimulation sim = ball(elastic(), viscous());
  run(sim, 3);
  double free = sim.body.extent(2);
  fft::Body plate;
  plate.id = "weight";
  plate.shape = "box";
  plate.size = {.5, .5, .08};
  plate.mass = 40;
  plate.restitution = 0;
  plate.position = {0, 0, sim.body.maxCoordinate(2) + .04 + .05};
  sim.rigid.bodies.push_back(plate);
  sim.guideRigidBodies = true;
  run(sim, 3);
  double loaded = sim.body.extent(2);
  const fft::Body& w = sim.rigid.bodies[0];
  double z = w.position.z(), contact = 0;
  for (int n = 0; n < 240; ++n) {
    sim.step();
    contact += sim.rigidContactForce.z() / 240;
  }
  double later = sim.body.extent(2);
  std::printf("TLED weight: loaded height %.1f%% of free (%.1f%% a second later), weight moved %.4f m, contact force %.0f N "
              "(weight %.0f N), ground %.0f N\n",
              100 * loaded / free, 100 * later / free, w.position.z() - z, -contact, plate.mass * 9.81,
              sim.staticContactForce.z());
  require(loaded / free < .95, "Weight compresses the ball");
  require(std::abs(later - loaded) / free < .01, "Ball stays compressed under the sustained load");
  require(std::abs(-contact / (plate.mass * 9.81) - 1) < .05, "Ball carries the weight");
  sim.rigid.bodies.clear();
  run(sim, 3);
  double unloaded = sim.body.extent(2) / free;
  std::printf("TLED weight removed: height %.1f%% of free\n", 100 * unloaded);
  require(std::abs(unloaded - 1) < .02, "Ball recovers when the weight is removed");
}

// Heinstein contact between the ball and a free rigid sphere in zero gravity: the total
// momentum of both is kept (equal and opposite contact impulses).
void contactMomentum() {
  fft::DeformableBody body(fft::TetMesh::sphere(kRadius, 1, 3), elastic());
  fft::DeformableSimulation sim(body, kDt);
  sim.gravity = Vec3::Zero();
  sim.groundZ = -100;
  sim.body.setVelocity({2, 0, 0});
  sim.useTled(viscous());
  fft::Body ball;
  ball.shape = "sphere";
  ball.radius = .1;
  ball.mass = 5;
  ball.position = {.4, .03, 0};
  sim.rigid.bodies.push_back(ball);
  sim.rigid.ground_z = -100;
  auto total = [&] { return Vec3(sim.body.momentum() + sim.rigid.bodies[0].mass * sim.rigid.bodies[0].velocity); };
  Vec3 before = total();
  run(sim, .5);
  Vec3 after = total();
  std::printf("TLED contact with a free rigid sphere: momentum (%.4f, %.4f, %.4f) -> (%.4f, %.4f, %.4f) N s, sphere speed %.2f m/s\n",
              before.x(), before.y(), before.z(), after.x(), after.y(), after.z(), sim.rigid.bodies[0].velocity.norm());
  require(sim.rigid.bodies[0].velocity.x() > .5, "The ball pushes the sphere");
  require((after - before).norm() < .01 * before.norm(), "Contact keeps the total momentum");
}

// The analytic contact plate (Algorithm 2): a plate pressing the ball onto the ground, then
// held: the ball is squeezed to the gap, and the plate's and the ground's forces balance
// (plus the ball's weight).
void plateCompression() {
  fft::DeformableSimulation sim = ball(elastic(), viscous());
  run(sim, 1);
  double top = sim.body.maxCoordinate(2), target = .75 * top;
  fft::ContactPlate plate{{-.5, -.5, top}, {-.5, .5, top}, {.5, -.5, top}};  // normal -z
  plate.velocity = {0, 0, -.2};
  sim.plates.push_back(plate);
  while (sim.plates[0].a.z() > target) sim.step();
  sim.plates[0].velocity.setZero();
  run(sim, 2);
  double height = sim.body.maxCoordinate(2), weight = sim.body.totalMass() * 9.81;
  std::printf("TLED plate: gap %.4f m, ball top %.4f m, plate force %.1f N down, ground %.1f N up, ball weight %.1f N\n",
              sim.plates[0].a.z(), height, -sim.plateContactForce.z(), sim.staticContactForce.z(), weight);
  require(std::abs(height - sim.plates[0].a.z()) < 1e-3, "Ball is squeezed to the plate gap");
  require(-sim.plateContactForce.z() > 5 * weight, "The plate presses the ball");
  require(std::abs(sim.staticContactForce.z() + sim.plateContactForce.z() - weight) < .02 * sim.staticContactForce.z(),
          "Plate and ground forces balance");
}

// All four models and both integrators: a ball dropped from 0.3 m stops bouncing and sits on
// the ground (it may still roll a little), keeping its shape and volume.
void modelsAndIntegrators() {
  for (Model model : {Model::NeoHookean, Model::Polynomial, Model::ArrudaBoyce, Model::TransverselyIsotropic})
    for (auto integrator : {fft::TledSolver::Integrator::CentralDifference, fft::TledSolver::Integrator::ExplicitNewmark}) {
      Options o = options(model);
      o.integrator = integrator;
      o.material.isochoric_relaxation = {{.3, .02}};
      fft::DeformableSimulation sim = ball(elastic(), o, .3);
      run(sim, 3);
      double highest = 0, lowest = 1e9, error = 0;
      for (int n = 0; n < 120; ++n) {
        sim.step();
        highest = std::max(highest, sim.body.centreOfMass().z());
        lowest = std::min(lowest, sim.body.minCoordinate(2));
        error = std::max(error, shapeError(sim.body));
      }
      std::printf("TLED %s, %s: centre at most %.4f m in the 4th second, lowest point %.4f m, shape error %.2f%%, volume %+.2f%%, "
                  "speed %.3f m/s\n",
                  fft::HyperelasticMaterial::name(model),
                  integrator == fft::TledSolver::Integrator::CentralDifference ? "central difference" : "explicit Newmark",
                  highest, lowest, 100 * error, 100 * (sim.body.volume() / sim.body.mesh().volume() - 1),
                  sim.body.momentum().norm() / sim.body.totalMass());
      require(highest < kRadius && lowest > -1e-3 && error < .03, "Ball stops bouncing and sits on the ground");
    }
}

// The CUDA kernels (float) follow the CPU (double).
void gpu() {
  if (!fft::TledSolver::gpuAvailable()) {
    std::printf("no GPU: skipping the TLED GPU comparison\n");
    return;
  }
  for (bool newmark : {false, true}) {
    Options o = viscous();
    o.integrator = newmark ? fft::TledSolver::Integrator::ExplicitNewmark : fft::TledSolver::Integrator::CentralDifference;
    fft::DeformableSimulation cpu = ball(elastic(), o, .5);
    o.device = fft::TledSolver::Device::Gpu;
    fft::DeformableSimulation gpu = ball(elastic(), o, .5);
    double worst = 0;
    for (int n = 0; n < 2 * 240; ++n) {
      cpu.step(), gpu.step();
      for (size_t i = 0; i < cpu.body.x.size(); ++i) worst = std::max(worst, (cpu.body.x[i] - gpu.body.x[i]).norm());
    }
    std::printf("TLED GPU vs CPU (%s): 2 s drop, largest vertex distance %.2e m, heights %.4f / %.4f m\n",
                newmark ? "explicit Newmark" : "central difference", worst, cpu.body.extent(2), gpu.body.extent(2));
    require(worst < 2e-3, "GPU and CPU TLED agree");
  }
}
}  // namespace

int main() {
  constitutive();
  rigidMotion();
  patchTest();
  locking();
  timeIntegration();
  relaxation();
  elasticRecovery();
  sustainedCompression();
  contactMomentum();
  plateCompression();
  modelsAndIntegrators();
  gpu();
}
