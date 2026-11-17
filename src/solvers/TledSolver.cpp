#include "fft/solvers/TledSolver.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#ifdef FFT_CUDA
#include "fft/solvers/TledGpu.hpp"
#endif
namespace fft {

#ifdef FFT_CUDA
bool TledSolver::gpuAvailable() { return TledGpu::available(); }
#else
class TledGpu {};  // CPU-only build: no GPU backend
bool TledSolver::gpuAvailable() { return false; }
#endif

namespace {
static_assert(sizeof(Vec3) == 3 * sizeof(double), "Vec3 arrays are used as plain double arrays");
const double* raw(const std::vector<Vec3>& v) { return reinterpret_cast<const double*>(v.data()); }

Eigen::Matrix3d toEigen(const tled::M3<double>& a) {
  Eigen::Matrix3d m;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) m(r, c) = a(r, c);
  return m;
}

template <class To, class From>
tled::Material<To> convert(const tled::Material<From>& m) {
  tled::Material<To> r;
  r.model = m.model;
  r.mu = To(m.mu), r.kappa = To(m.kappa);
  r.c10 = To(m.c10), r.c01 = To(m.c01), r.c20 = To(m.c20), r.c11 = To(m.c11), r.c02 = To(m.c02);
  r.invD1 = To(m.invD1), r.invD2 = To(m.invD2), r.lockingStretch = To(m.lockingStretch), r.eta = To(m.eta);
  for (int i = 0; i < 3; ++i) r.a0[i] = To(m.a0[i]);
  r.isoTerms = m.isoTerms, r.volTerms = m.volTerms;
  for (int i = 0; i < tled::kMaxPronyTerms; ++i) {
    r.isoAlpha[i] = To(m.isoAlpha[i]), r.isoTau[i] = To(m.isoTau[i]);
    r.volAlpha[i] = To(m.volAlpha[i]), r.volTau[i] = To(m.volTau[i]);
  }
  return r;
}
}  // namespace

TledSolver::TledSolver(const DeformableBody& body, const Options& options)
    : nodes(body.x.size()), elements(body.mesh().tets.size()) {
  const TetMesh& m = body.mesh();
  // Reference shape-function derivatives (total Lagrangian: computed once): dh_1..3 are the rows
  // of D_m^-1, dh_0 = -(dh_1 + dh_2 + dh_3).
  std::vector<std::vector<std::pair<int, int>>> incident(nodes);
  nodeVolume.assign(nodes, 0);
  for (size_t e = 0; e < elements; ++e) {
    const Eigen::Matrix3d& inverse = body.restInverse(e);
    Vec3 g[4];
    for (int i = 1; i < 4; ++i) g[i] = inverse.row(i - 1).transpose();
    g[0] = -(g[1] + g[2] + g[3]);
    for (int i = 0; i < 4; ++i) {
      tets.push_back(m.tets[e][i]);
      for (int a = 0; a < 3; ++a) dh.push_back(g[i][a]);
      incident[m.tets[e][i]].push_back({int(e), i});
      nodeVolume[m.tets[e][i]] += body.restVolume(e) / 4;
    }
    volume.push_back(body.restVolume(e));
    // Smallest altitude: dh_i is the gradient of vertex i's barycentric coordinate, which goes
    // from 0 on the opposite face to 1 at the vertex, so the altitude onto that face is 1 / |dh_i|.
    double smallest = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) smallest = std::min(smallest, 1 / g[i].norm());
    altitude.push_back(smallest);
  }
  nodeStart.push_back(0);
  for (const auto& list : incident) {
    for (auto [e, i] : list) nodeElements.push_back(e), nodeElements.push_back(i);
    nodeStart.push_back(int(nodeElements.size() / 2));
  }
  acceleration.assign(3 * nodes, 0);
  forces.assign(12 * elements, 0);
  elementJ.assign(elements, 1);
  nodeJ.assign(nodes, 1);
  fixed.assign(3 * nodes, 0);
  fixedPosition.assign(3 * nodes, 0);
  setOptions(options);
}

TledSolver::~TledSolver() = default;

tled::Mesh<double> TledSolver::mesh() const {
  tled::Mesh<double> r;
  r.elementCount = int(elements), r.nodeCount = int(nodes);
  r.tets = tets.data(), r.dh = dh.data(), r.volume = volume.data(), r.nodeVolume = nodeVolume.data();
  r.nodeStart = nodeStart.data(), r.nodeElements = nodeElements.data();
  return r;
}

void TledSolver::setOptions(const Options& options) {
  if (options.device == Device::Gpu && !gpuAvailable()) throw std::runtime_error("TLED: no CUDA GPU available");
  if (!(options.timestepSafety > 0 && options.timestepSafety <= 1))
    throw std::runtime_error("TLED: the timestep safety factor must lie in (0, 1]");
  // The parameters are checked against the body's E and nu in every step (kernelMaterial).
  const auto& h = options.material;
  if (h.isochoric_relaxation.size() > size_t(tled::kMaxPronyTerms) || h.volumetric_relaxation.size() > size_t(tled::kMaxPronyTerms))
    throw std::runtime_error("TLED: at most 2 Prony terms each");
  size_t before = opts.material.isochoric_relaxation.size() + opts.material.volumetric_relaxation.size();
  size_t after = h.isochoric_relaxation.size() + h.volumetric_relaxation.size();
  syncViscousState();
  bool reset = visco.size() != 9 * after * elements || before != after;
  opts = options;
  if (reset) visco.assign(9 * after * elements, 0);
#ifdef FFT_CUDA
  if (opts.device == Device::Gpu) {
    if (!gpu) {
      std::vector<float> dhf(dh.begin(), dh.end()), volumef(volume.begin(), volume.end()),
          nodeVolumef(nodeVolume.begin(), nodeVolume.end());
      tled::Mesh<float> host;
      host.elementCount = int(elements), host.nodeCount = int(nodes);
      host.tets = tets.data(), host.dh = dhf.data(), host.volume = volumef.data(), host.nodeVolume = nodeVolumef.data();
      host.nodeStart = nodeStart.data(), host.nodeElements = nodeElements.data();
      gpu = std::make_unique<TledGpu>(host);
    }
    gpu->setViscousState(std::vector<float>(visco.begin(), visco.end()));
  } else {
    gpu.reset();
  }
#endif
}

void TledSolver::syncViscousState() const {
#ifdef FFT_CUDA
  if (!viscoOnGpu || !gpu) return;
  std::vector<float> q;
  gpu->viscousState(q);
  visco.assign(q.begin(), q.end());
#endif
  viscoOnGpu = false;
}

void TledSolver::resetViscousState() {
  std::fill(visco.begin(), visco.end(), 0);
  viscoOnGpu = false;
#ifdef FFT_CUDA
  if (gpu) gpu->setViscousState(std::vector<float>(visco.size(), 0));
#endif
}

tled::Material<double> TledSolver::kernelMaterial(const DeformableMaterial& elastic) const {
  const HyperelasticMaterial& h = opts.material;
  h.validate(elastic);
  if (elastic.plastic())
    throw std::runtime_error("TLED has no elastoplasticity: set the yield strength to 0 or use the corotational solver");
  tled::Material<double> m;
  m.model = int(h.model);
  m.mu = elastic.lameMu();
  m.kappa = elastic.lameLambda() + 2 * m.mu / 3;
  m.c01 = h.c01, m.c10 = m.mu / 2 - h.c01, m.c20 = h.c20, m.c11 = h.c11, m.c02 = h.c02;
  m.invD1 = m.kappa / 2, m.invD2 = h.d2 > 0 ? 1 / h.d2 : 0;
  m.lockingStretch = h.locking_stretch;
  m.eta = h.fibre_stiffness;
  Vec3 a = h.fibre_direction.normalized();
  for (int i = 0; i < 3; ++i) m.a0[i] = a[i];
  m.isoTerms = int(h.isochoric_relaxation.size());
  m.volTerms = int(h.volumetric_relaxation.size());
  for (int i = 0; i < m.isoTerms; ++i) m.isoAlpha[i] = h.isochoric_relaxation[i].alpha, m.isoTau[i] = h.isochoric_relaxation[i].tau;
  for (int i = 0; i < m.volTerms; ++i) m.volAlpha[i] = h.volumetric_relaxation[i].alpha, m.volTau[i] = h.volumetric_relaxation[i].tau;
  return m;
}

// Smallest element altitude over the dilatational wave speed sqrt((kappa + 4/3 mu0 + 4 eta) / rho),
// with mu0 = 2 (dPsi/dI1b + dPsi/dI2b) at rest, the small-strain shear modulus of the model.
double TledSolver::criticalTimestep(const DeformableBody& body) const {
  tled::Material<double> m = kernelMaterial(body.material());
  tled::Invariants<double> rest{1, 3, 3, 1, 3, 3, 1, 1};
  double psi1, psi2, psi4, psiJ;
  tled::energyDerivatives(rest, m, psi1, psi2, psi4, psiJ);
  double kappa = m.model == tled::kPolynomial ? 2 * m.invD1 : m.kappa;
  double modulus = kappa + 4.0 / 3 * 2 * (psi1 + psi2) + 4 * m.eta;
  double speed = std::sqrt(modulus / body.material().density);
  return *std::min_element(altitude.begin(), altitude.end()) / speed;
}

int TledSolver::substeps(const DeformableBody& body, double dt) const {
  return std::max(1, int(std::ceil(dt / (opts.timestepSafety * criticalTimestep(body)) - 1e-9)));
}

void TledSolver::fix(size_t vertex, int axis, double position) {
  if (vertex >= nodes || axis < 0 || axis > 2) throw std::runtime_error("TLED: invalid constraint");
  fixed[3 * vertex + axis] = 1;
  fixedPosition[3 * vertex + axis] = position;
}

void TledSolver::releaseAll() { std::fill(fixed.begin(), fixed.end(), 0); }

void TledSolver::averagedJacobians(const double* x, std::vector<double>& eJ, std::vector<double>& nJ) const {
  tled::Mesh<double> me = mesh();
  eJ.resize(elements), nJ.resize(nodes);
  for (int e = 0; e < int(elements); ++e) tled::elementJacobian(e, me, x, eJ.data());
  for (int n = 0; n < int(nodes); ++n) tled::nodalJacobian(n, me, eJ.data(), nJ.data());
}

void TledSolver::step(DeformableBody& body, double dt, const Vec3& gravity, const std::vector<Vec3>& externalForces,
                      DeformableContact* contacts) {
  int n = substeps(body, dt);
  for (int k = 0; k < n; ++k) substep(body, dt / n, gravity, externalForces, contacts);
}

void TledSolver::substep(DeformableBody& body, double dt, const Vec3& gravity, const std::vector<Vec3>& externalForces,
                         DeformableContact* contacts) {
  if (body.x.size() != nodes) throw std::runtime_error("TLED: the body does not match the solver's mesh");
  if (!externalForces.empty() && externalForces.size() != nodes)
    throw std::runtime_error("TLED: one external force per vertex expected");
  const DeformableMaterial& elastic = body.material();
  tled::Material<double> material = kernelMaterial(elastic);
  const double alphaD = elastic.mass_damping;
  const bool newmark = opts.integrator == Integrator::ExplicitNewmark;
  const bool averaged = opts.element == Element::AveragedPressureTet;
  const auto& mass = body.masses();

  // R_ext: gravity and the external loads.
  std::vector<double> external(3 * nodes), xNew(3 * nodes);
  for (size_t i = 0; i < nodes; ++i) {
    Vec3 f = mass[i] * gravity + (externalForces.empty() ? Vec3::Zero() : externalForces[i]);
    for (int a = 0; a < 3; ++a) external[3 * i + a] = f[a];
  }
  double* v = reinterpret_cast<double*>(body.v.data());
  const double* x = raw(body.x);

  if (opts.device == Device::Gpu) {
#ifdef FFT_CUDA
    // float positions relative to the first vertex (small numbers keep the float resolution)
    std::vector<float> xf(3 * nodes), vf(v, v + 3 * nodes), af(acceleration.begin(), acceleration.end()),
        ef(external.begin(), external.end()), mf(mass.begin(), mass.end()), xNewf(3 * nodes);
    for (size_t k = 0; k < 3 * nodes; ++k) xf[k] = float(x[k] - x[k % 3]);
    gpu->predict(convert<float>(material), float(alphaD), float(dt), averaged, newmark, mf.data(), ef.data(), xf.data(),
                 vf.data(), af.data(), xNewf.data());
    viscoOnGpu = material.viscousTerms() > 0;
    // Positions: the GPU's float increment on top of the double position keeps the double precision.
    for (size_t k = 0; k < 3 * nodes; ++k) xNew[k] = x[k] + (double(xNewf[k]) - double(xf[k]));
    if (newmark)
      for (size_t k = 0; k < 3 * nodes; ++k) v[k] = vf[k], acceleration[k] = af[k];
#endif
  } else {
    // Element loop(s), then the node loop (Algorithm 1).
    tled::Mesh<double> me = mesh();
    if (averaged) averagedJacobians(x, elementJ, nodeJ);
    for (int e = 0; e < int(elements); ++e)
      tled::elementForces(e, me, x, averaged ? nodeJ.data() : nullptr, material, dt, visco.data(), true, forces.data());
    for (int i = 0; i < int(nodes); ++i) {
      double rInt[3], rEff[3];
      tled::gatherForce(i, me, forces.data(), rInt);
      for (int a = 0; a < 3; ++a) rEff[a] = external[3 * i + a] - rInt[a];
      if (newmark)
        tled::explicitNewmark(mass[i], alphaD, dt, x + 3 * i, v + 3 * i, acceleration.data() + 3 * i, rEff, xNew.data() + 3 * i);
      else
        tled::centralDifference(mass[i], alphaD, dt, x + 3 * i, v + 3 * i, rEff, xNew.data() + 3 * i);
    }
  }
  for (double value : xNew)
    if (!std::isfinite(value)) throw std::runtime_error("TLED: the explicit step diverged (timestep above the critical one?)");

  // Contacts (prediction-correction): Heinstein response force from the predicted gap, applied
  // by a second evaluation of the update: both integrators move the node by dt^2 f / m', m' = m (1 + alpha_D dt / 2).
  for (size_t i = 0; contacts && i < nodes; ++i) {
    Vec3 predicted(xNew[3 * i], xNew[3 * i + 1], xNew[3 * i + 2]);
    DeformableContact::Hit hit;
    if (!contacts->find(predicted, hit)) continue;
    const Vec3& n = hit.normal;
    double ms = mass[i], mm = contacts->massAlongNormal(hit, predicted);
    double betaS = std::isinf(mm) ? 1 : mm / (ms + mm);
    double gap = -hit.depth;
    Vec3 f = -n * betaS * ms * gap / (dt * dt);  // eq. 23
    // Coulomb friction: oppose the tangential slip relative to the surface over this step.
    Vec3 slip = predicted - body.x[i] - dt * hit.surfaceVelocity;
    Vec3 tangential = slip - slip.dot(n) * n;
    double slide = tangential.norm();
    if (slide > 1e-15) f -= std::min(betaS * ms * slide / (dt * dt), elastic.friction * f.norm()) / slide * tangential;
    double effective = ms * (1 + alphaD * dt / 2);
    Vec3 dx = dt * dt / effective * f;
    for (int a = 0; a < 3; ++a) {
      xNew[3 * i + a] += dx[a];
      if (newmark) v[3 * i + a] += dt / 2 * f[a] / effective, acceleration[3 * i + a] += f[a] / effective;
    }
    contacts->react(hit, predicted + dx, dt * f);
  }

  // Dirichlet constraints, velocities, commit.
  for (size_t k = 0; k < 3 * nodes; ++k) {
    if (fixed[k]) {
      xNew[k] = fixedPosition[k];
      if (newmark) v[k] = acceleration[k] = 0;
    }
    if (!newmark) v[k] = (xNew[k] - x[k]) / dt;  // half-step velocity of the central difference
  }
  double* xw = reinterpret_cast<double*>(body.x.data());
  std::copy(xNew.begin(), xNew.end(), xw);
}

std::vector<Vec3> TledSolver::internalForces(const DeformableBody& body) const {
  syncViscousState();
  tled::Material<double> material = kernelMaterial(body.material());
  tled::Mesh<double> me = mesh();
  const double* x = raw(body.x);
  std::vector<double> eJ, nJ, f(12 * elements), q = visco;
  bool averaged = opts.element == Element::AveragedPressureTet;
  if (averaged) averagedJacobians(x, eJ, nJ);
  for (int e = 0; e < int(elements); ++e)
    tled::elementForces(e, me, x, averaged ? nJ.data() : nullptr, material, 0.0, q.data(), false, f.data());
  std::vector<Vec3> result(nodes);
  for (int i = 0; i < int(nodes); ++i) tled::gatherForce(i, me, f.data(), result[i].data());
  return result;
}

tled::M3<double> TledSolver::modifiedF(const DeformableBody& body, size_t t, const std::vector<double>* nJ) const {
  tled::M3<double> F = tled::deformationGradient(int(t), mesh(), raw(body.x));
  if (!nJ) return F;
  double averaged = 0;
  for (int i = 0; i < 4; ++i) averaged += (*nJ)[tets[4 * t + i]] / 4;
  double J = tled::determinant(F);
  return J > 0 && averaged > 0 ? std::cbrt(averaged / J) * F : F;
}

double TledSolver::strainEnergy(const DeformableBody& body) const {
  tled::Material<double> material = kernelMaterial(body.material());
  std::vector<double> eJ, nJ;
  bool averaged = opts.element == Element::AveragedPressureTet;
  if (averaged) averagedJacobians(raw(body.x), eJ, nJ);
  double sum = 0;
  for (size_t t = 0; t < elements; ++t) sum += volume[t] * tled::strainEnergy(modifiedF(body, t, averaged ? &nJ : nullptr), material);
  return sum;
}

Eigen::Matrix3d TledSolver::secondPiola(const DeformableBody& body, size_t t) const {
  syncViscousState();
  tled::Material<double> material = kernelMaterial(body.material());
  std::vector<double> eJ, nJ;
  bool averaged = opts.element == Element::AveragedPressureTet;
  if (averaged) averagedJacobians(raw(body.x), eJ, nJ);
  std::vector<double> q(visco.begin() + 9 * material.viscousTerms() * t, visco.begin() + 9 * material.viscousTerms() * (t + 1));
  return toEigen(tled::stress(modifiedF(body, t, averaged ? &nJ : nullptr), material, 0.0, q.data(), false));
}

Eigen::Matrix3d TledSolver::cauchyStress(const DeformableBody& body, size_t t) const {
  std::vector<double> eJ, nJ;
  bool averaged = opts.element == Element::AveragedPressureTet;
  if (averaged) averagedJacobians(raw(body.x), eJ, nJ);
  Eigen::Matrix3d F = toEigen(modifiedF(body, t, averaged ? &nJ : nullptr));
  return F * secondPiola(body, t) * F.transpose() / F.determinant();
}

std::vector<double> TledSolver::vonMises(const DeformableBody& body) const {
  syncViscousState();
  tled::Material<double> material = kernelMaterial(body.material());
  std::vector<double> eJ, nJ, result(elements);
  bool averaged = opts.element == Element::AveragedPressureTet;
  if (averaged) averagedJacobians(raw(body.x), eJ, nJ);
  for (size_t t = 0; t < elements; ++t) {
    tled::M3<double> Ft = modifiedF(body, t, averaged ? &nJ : nullptr);
    const double* q = visco.data() + 9 * material.viscousTerms() * t;
    std::vector<double> copy(q, q + 9 * material.viscousTerms());
    Eigen::Matrix3d F = toEigen(Ft), S = toEigen(tled::stress(Ft, material, 0.0, copy.data(), false));
    Eigen::Matrix3d s = F * S * F.transpose() / F.determinant();
    Eigen::Matrix3d deviator = s - s.trace() / 3 * Eigen::Matrix3d::Identity();
    result[t] = std::sqrt(1.5 * deviator.squaredNorm());
  }
  return result;
}
}
