#include "fft/solvers/DeformableSolver.hpp"
#include <Eigen/Sparse>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace fft {

namespace {
using Matrix12d = Eigen::Matrix<double, 12, 12>;
using Vector12d = Eigen::Matrix<double, 12, 1>;
using SparseMatrix = Eigen::SparseMatrix<double, Eigen::RowMajor>;

// Voigt strain (engineering shears) <-> symmetric tensor
Eigen::Matrix3d toTensor(const Vector6d& e) {
  Eigen::Matrix3d m;
  m << e[0], e[3] / 2, e[5] / 2, e[3] / 2, e[1], e[4] / 2, e[5] / 2, e[4] / 2, e[2];
  return m;
}
Vector6d toVoigt(const Eigen::Matrix3d& m) {
  Vector6d e;
  e << m(0, 0), m(1, 1), m(2, 2), 2 * m(0, 1), 2 * m(1, 2), 2 * m(0, 2);
  return e;
}

// The tet's state in its rotated frame: R, local displacements u = R^T x - X.
struct Element {
  Eigen::Matrix3d R;
  Vector12d u;
};
Element element(const DeformableBody& body, size_t t) {
  Element e;
  e.R = body.rotation(t);
  const auto& tet = body.mesh().tets[t];
  for (int i = 0; i < 4; ++i) e.u.segment<3>(3 * i) = e.R.transpose() * body.x[tet[i]] - body.mesh().vertices[tet[i]];
  return e;
}

// Local elastic force (rotated frame): -K_e u + V B^T E eps_p = -V B^T E (B u - eps_p).
Vector12d localForce(const DeformableBody& body, size_t t, const Vector12d& u, const Eigen::Matrix<double, 6, 6>& E) {
  const Matrix6x12d& B = body.strainMatrix(t);
  return -body.restVolume(t) * B.transpose() * (E * (B * u - body.plasticStrain[t]));
}

// A contact constraint on one vertex: normal velocity fixed to `speed`; while it sticks
// (static friction), the tangential velocity is also fixed to the surface's.
struct Constraint {
  bool active = false, stick = true;
  DeformableContact::Hit hit;
  double speed = 0;

  Vec3 velocity() const {  // the constrained velocity (sticking) or its normal part (sliding)
    const Vec3& n = hit.normal;
    Vec3 tangential = stick ? Vec3(hit.surfaceVelocity - hit.surfaceVelocity.dot(n) * n) : Vec3::Zero();
    return tangential + speed * n;
  }
};

// Modified preconditioned conjugate gradient (Baraff & Witkin 1998): solves A v = b in the
// unconstrained directions while every constrained vertex keeps its constrained velocity.
// The filter removes the constrained components of a vertex's vector (the normal one, or all
// three while sticking); Jacobi preconditioner.
void filteredPcg(const SparseMatrix& A, const Eigen::VectorXd& b, const std::vector<Constraint>& c,
                 Eigen::VectorXd& v) {
  const Eigen::Index n = b.size();
  auto filter = [&](Eigen::VectorXd& y) {
    for (size_t i = 0; i < c.size(); ++i) {
      if (!c[i].active) continue;
      const Vec3& normal = c[i].hit.normal;
      if (c[i].stick)
        y.segment<3>(3 * i).setZero();
      else
        y.segment<3>(3 * i) -= normal * normal.dot(y.segment<3>(3 * i));
    }
  };
  filter(v);
  for (size_t i = 0; i < c.size(); ++i)
    if (c[i].active) v.segment<3>(3 * i) += c[i].velocity();
  Eigen::VectorXd inverseDiagonal = A.diagonal().cwiseInverse();
  Eigen::VectorXd filteredB = b;
  filter(filteredB);
  double target = filteredB.dot(inverseDiagonal.cwiseProduct(filteredB)) * 1e-20;
  Eigen::VectorXd r = b - A * v;
  filter(r);
  Eigen::VectorXd s = inverseDiagonal.cwiseProduct(r), d = s, q(n);
  filter(d);
  double delta = r.dot(s);
  for (Eigen::Index iteration = 0; iteration < 4 * n && delta > target; ++iteration) {
    q = A * d;
    filter(q);
    double alpha = delta / d.dot(q);
    v += alpha * d;
    r -= alpha * q;
    s = inverseDiagonal.cwiseProduct(r);
    double previous = delta;
    delta = r.dot(s);
    d = s + (delta / previous) * d;
    filter(d);
  }
}
}  // namespace

std::vector<Vec3> DeformableSolver::elasticForces(const DeformableBody& body) {
  std::vector<Vec3> f(body.x.size(), Vec3::Zero());
  Eigen::Matrix<double, 6, 6> E = body.elasticityMatrix();
  for (size_t t = 0; t < body.mesh().tets.size(); ++t) {
    Element e = element(body, t);
    Vector12d local = localForce(body, t, e.u, E);
    for (int i = 0; i < 4; ++i) f[body.mesh().tets[t][i]] += e.R * local.segment<3>(3 * i);
  }
  return f;
}

// J2 radial return with linear isotropic hardening (small strain, in the rotated frame).
// Trial elastic strain eps_e = eps - eps_p, deviatoric trial stress s = 2 mu dev(eps_e),
// sigma_vm = sqrt(3/2) |s|. If f = sigma_vm - (sigma_y + H alpha) > 0:
// dgamma = f / (3 mu + H), eps_p += dgamma sqrt(3/2) s / |s|, alpha += dgamma.
int DeformableSolver::updatePlasticity(DeformableBody& body) {
  const DeformableMaterial& m = body.material();
  if (!m.plastic()) return 0;
  double mu = m.lameMu();
  int yielded = 0;
  for (size_t t = 0; t < body.mesh().tets.size(); ++t) {
    Eigen::Matrix3d elastic = toTensor(body.strain(t) - body.plasticStrain[t]);
    Eigen::Matrix3d deviator = elastic - elastic.trace() / 3 * Eigen::Matrix3d::Identity();
    Eigen::Matrix3d s = 2 * mu * deviator;
    double norm = s.norm(), vonMises = std::sqrt(1.5) * norm;
    double yield = m.yield_strength + m.hardening * body.equivalentPlasticStrain[t];
    double excess = vonMises - yield;
    if (excess <= 1e-9 * yield) continue;  // on or inside the yield surface (up to round-off)
    double dgamma = excess / (3 * mu + m.hardening);
    body.plasticStrain[t] += toVoigt(std::sqrt(1.5) * dgamma / norm * s);
    body.equivalentPlasticStrain[t] += dgamma;
    ++yielded;
  }
  return yielded;
}

void DeformableSolver::step(DeformableBody& body, double dt, const Vec3& gravity,
                            const std::vector<Vec3>& externalForces, DeformableContact* contacts) const {
  const size_t n = body.x.size();
  if (!externalForces.empty() && externalForces.size() != n)
    throw std::runtime_error("DeformableSolver::step: one external force per vertex expected");
  updatePlasticity(body);

  const DeformableMaterial& m = body.material();
  const double alpha = m.mass_damping, beta = m.damping;
  const auto& mass = body.masses();
  Eigen::Matrix<double, 6, 6> E = body.elasticityMatrix();

  // b = M v + dt (f_elastic + f_ext + M g),  A = (1 + dt alpha) M + (dt beta + dt^2) K'.
  Eigen::VectorXd b(3 * n), v(3 * n);
  std::vector<Eigen::Triplet<double>> entries;
  entries.reserve(144 * body.mesh().tets.size() + 3 * n);
  for (size_t i = 0; i < n; ++i) {
    Vec3 force = mass[i] * gravity + (externalForces.empty() ? Vec3::Zero() : externalForces[i]);
    b.segment<3>(3 * i) = mass[i] * body.v[i] + dt * force;
    v.segment<3>(3 * i) = body.v[i];
    for (int a = 0; a < 3; ++a) entries.emplace_back(3 * i + a, 3 * i + a, (1 + dt * alpha) * mass[i]);
  }
  const double stiffnessScale = dt * beta + dt * dt;
  for (size_t t = 0; t < body.mesh().tets.size(); ++t) {
    const auto& tet = body.mesh().tets[t];
    Element e = element(body, t);
    const Matrix6x12d& B = body.strainMatrix(t);
    Matrix12d K = body.restVolume(t) * B.transpose() * E * B;
    Vector12d local = localForce(body, t, e.u, E);
    for (int i = 0; i < 4; ++i) {
      b.segment<3>(3 * tet[i]) += dt * (e.R * local.segment<3>(3 * i));
      for (int j = 0; j < 4; ++j) {
        Eigen::Matrix3d block = stiffnessScale * e.R * K.block<3, 3>(3 * i, 3 * j) * e.R.transpose();
        for (int a = 0; a < 3; ++a)
          for (int c = 0; c < 3; ++c) entries.emplace_back(3 * tet[i] + a, 3 * tet[j] + c, block(a, c));
      }
    }
  }
  SparseMatrix A(3 * n, 3 * n);
  A.setFromTriplets(entries.begin(), entries.end());  // duplicates are summed

  // Active set: solve; constrain vertices that would end up inside an obstacle (sticking at
  // first); a sticking vertex whose friction impulse would exceed mu times its normal impulse
  // starts sliding; a constraint that would pull is released; repeat until nothing changes.
  // The constraint impulse of a vertex (N s) is its residual A v - b.
  std::vector<Constraint> constraints(n);
  for (int round = 0; round < 10; ++round) {
    filteredPcg(A, b, constraints, v);
    if (!v.allFinite()) throw std::runtime_error("DeformableSolver: linear solve failed");
    if (!contacts) break;
    Eigen::VectorXd impulse = A * v - b;
    bool changed = false;
    for (size_t i = 0; i < n; ++i) {
      Constraint& c = constraints[i];
      if (c.active) {
        Vec3 push = impulse.segment<3>(3 * i);
        double normal = c.hit.normal.dot(push);
        if (normal < 0) {
          c.active = false, changed = true;  // would pull
        } else if (c.stick && (push - normal * c.hit.normal).norm() > m.friction * normal) {
          c.stick = false, changed = true;   // static friction exceeded: slide
        }
        continue;
      }
      Vec3 predicted = body.x[i] + dt * v.segment<3>(3 * i);
      DeformableContact::Hit hit;
      if (!contacts->find(predicted, hit)) continue;
      Vec3 surface = predicted + hit.depth * hit.normal;
      c.active = c.stick = true;
      c.hit = hit;
      c.speed = (surface - body.x[i]).dot(hit.normal) / dt;
      changed = true;
    }
    if (!changed) break;
  }

  // Contact impulses; sliding vertices get kinetic Coulomb friction on the velocity relative
  // to the obstacle's surface (at most stopping the sliding).
  Eigen::VectorXd impulse = A * v - b;
  for (size_t i = 0; i < n; ++i) {
    Vec3 vi = v.segment<3>(3 * i);
    const Constraint& c = constraints[i];
    if (c.active) {
      const Vec3& normal = c.hit.normal;
      Vec3 push = impulse.segment<3>(3 * i);
      if (!c.stick) {
        push = normal * std::max(0.0, normal.dot(push));
        Vec3 relative = vi - c.hit.surfaceVelocity;
        Vec3 slide = relative - relative.dot(normal) * normal;
        double slideSpeed = slide.norm();
        if (slideSpeed > 1e-12) {
          double change = std::min(slideSpeed, m.friction * push.norm() / mass[i]);
          vi -= change / slideSpeed * slide;
          push -= mass[i] * change / slideSpeed * slide;
        }
      }
      contacts->react(c.hit, body.x[i] + dt * vi, push);
    }
    body.v[i] = vi;
    body.x[i] += dt * vi;
  }
}

// Fail loudly instead of producing fake physics: deformables run in fft_deform and
// fft_deform_fluid, not in the fft_app scene yet.
void DeformableSolver::step(Scene&, double) const {
  throw std::runtime_error("Deformable bodies are not part of the fft_app scene yet; use fft_deform / fft_deform_fluid");
}
}
