#include "fft/model/DeformableBody.hpp"
#include <Eigen/LU>
#include <Eigen/SVD>
#include <algorithm>
#include <stdexcept>
namespace fft {

DeformableBody::DeformableBody(const TetMesh& mesh, const DeformableMaterial& material)
    : x(mesh.vertices), v(mesh.vertices.size(), Vec3::Zero()), restMesh(mesh), mat(material) {
  if (!material.valid()) throw std::runtime_error("Invalid deformable material");
  for (const auto& t : mesh.tets) {
    Eigen::Matrix3d dm;
    for (int c = 0; c < 3; ++c) dm.col(c) = mesh.vertices[t[c + 1]] - mesh.vertices[t[0]];
    double volume = dm.determinant() / 6;
    if (!(volume > 0)) throw std::runtime_error("TetMesh has a degenerate or inverted tet");
    Eigen::Matrix3d inverse = dm.inverse();
    dmInverse.push_back(inverse);
    restVolumes.push_back(volume);
    // Shape function gradients: rows of D_m^-1 for vertices 1..3, minus their sum for vertex 0.
    Vec3 gradient[4];
    for (int i = 1; i < 4; ++i) gradient[i] = inverse.row(i - 1).transpose();
    gradient[0] = -(gradient[1] + gradient[2] + gradient[3]);
    Matrix6x12d B = Matrix6x12d::Zero();
    for (int i = 0; i < 4; ++i) {
      const Vec3& g = gradient[i];
      int c = 3 * i;
      B(0, c) = g.x();
      B(1, c + 1) = g.y();
      B(2, c + 2) = g.z();
      B(3, c) = g.y(), B(3, c + 1) = g.x();
      B(4, c + 1) = g.z(), B(4, c + 2) = g.y();
      B(5, c) = g.z(), B(5, c + 2) = g.x();
    }
    strainB.push_back(B);
  }
  resetPlasticity();
  computeMasses();
}

// Under a uniform scale f of the rest shape, D_m scales by f, so D_m^-1 and the strain matrix
// B (shape function gradients) scale by 1/f and the rest volumes by f^3.
void DeformableBody::scale(double factor) {
  if (!(factor > 0)) throw std::runtime_error("DeformableBody::scale: the factor must be positive");
  Vec3 restCentre = Vec3::Zero();
  for (const Vec3& p : restMesh.vertices) restCentre += p / double(restMesh.vertices.size());
  for (Vec3& p : restMesh.vertices) p = restCentre + factor * (p - restCentre);
  Vec3 centre = centreOfMass();
  for (Vec3& p : x) p = centre + factor * (p - centre);
  for (size_t t = 0; t < restMesh.tets.size(); ++t) {
    dmInverse[t] /= factor;
    strainB[t] /= factor;
    restVolumes[t] *= factor * factor * factor;
  }
  computeMasses();
}

void DeformableBody::setMaterial(const DeformableMaterial& material) {
  if (!material.valid()) throw std::runtime_error("Invalid deformable material");
  mat = material;
  computeMasses();
}

void DeformableBody::resetPlasticity() {
  plasticStrain.assign(restMesh.tets.size(), Vector6d::Zero());
  equivalentPlasticStrain.assign(restMesh.tets.size(), 0);
}

// Lumped masses: a quarter of each tet's mass goes to each of its vertices.
void DeformableBody::computeMasses() {
  mass.assign(x.size(), 0);
  for (size_t t = 0; t < restMesh.tets.size(); ++t)
    for (int i = 0; i < 4; ++i) mass[restMesh.tets[t][i]] += mat.density * restVolumes[t] / 4;
}

Eigen::Matrix<double, 6, 6> DeformableBody::elasticityMatrix() const {
  double mu = mat.lameMu(), lambda = mat.lameLambda();
  Eigen::Matrix<double, 6, 6> E = Eigen::Matrix<double, 6, 6>::Zero();
  E.topLeftCorner<3, 3>().setConstant(lambda);
  for (int i = 0; i < 3; ++i) E(i, i) = lambda + 2 * mu;
  for (int i = 3; i < 6; ++i) E(i, i) = mu;  // engineering shear strains
  return E;
}

Eigen::Matrix3d DeformableBody::deformationGradient(size_t t) const {
  const auto& tet = restMesh.tets[t];
  Eigen::Matrix3d ds;
  for (int c = 0; c < 3; ++c) ds.col(c) = x[tet[c + 1]] - x[tet[0]];
  return ds * dmInverse[t];
}

// Polar decomposition through the SVD F = U S V^T: R = U V^T. If F is inverted (det < 0), the
// direction of the smallest singular value is flipped so that R stays a rotation.
Eigen::Matrix3d DeformableBody::rotation(size_t t) const {
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(deformationGradient(t), Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d U = svd.matrixU(), V = svd.matrixV();
  if ((U * V.transpose()).determinant() < 0) U.col(2) *= -1;
  return U * V.transpose();
}

Vector6d DeformableBody::strain(size_t t) const {
  Eigen::Matrix3d R = rotation(t);
  const auto& tet = restMesh.tets[t];
  Eigen::Matrix<double, 12, 1> u;
  for (int i = 0; i < 4; ++i) u.segment<3>(3 * i) = R.transpose() * x[tet[i]] - restMesh.vertices[tet[i]];
  return strainB[t] * u;
}

Vector6d DeformableBody::stress(size_t t) const { return elasticityMatrix() * (strain(t) - plasticStrain[t]); }

double DeformableBody::vonMises(size_t t) const {
  Vector6d s = stress(t);
  double a = s[0] - s[1], b = s[1] - s[2], c = s[2] - s[0];
  return std::sqrt(.5 * (a * a + b * b + c * c) + 3 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]));
}

void DeformableBody::translate(const Vec3& offset) {
  for (Vec3& p : x) p += offset;
}

void DeformableBody::setVelocity(const Vec3& velocity) { std::fill(v.begin(), v.end(), velocity); }

double DeformableBody::totalMass() const {
  double sum = 0;
  for (double m : mass) sum += m;
  return sum;
}

Vec3 DeformableBody::centreOfMass() const {
  Vec3 sum = Vec3::Zero();
  for (size_t i = 0; i < x.size(); ++i) sum += mass[i] * x[i];
  return sum / totalMass();
}

Vec3 DeformableBody::momentum() const {
  Vec3 sum = Vec3::Zero();
  for (size_t i = 0; i < x.size(); ++i) sum += mass[i] * v[i];
  return sum;
}

double DeformableBody::kineticEnergy() const {
  double sum = 0;
  for (size_t i = 0; i < x.size(); ++i) sum += .5 * mass[i] * v[i].squaredNorm();
  return sum;
}

double DeformableBody::elasticEnergy() const {
  double sum = 0;
  Eigen::Matrix<double, 6, 6> E = elasticityMatrix();
  for (size_t t = 0; t < restMesh.tets.size(); ++t) {
    Vector6d elastic = strain(t) - plasticStrain[t];
    sum += .5 * restVolumes[t] * elastic.dot(E * elastic);
  }
  return sum;
}

double DeformableBody::gravityEnergy(const Vec3& gravity) const {
  double sum = 0;
  for (size_t i = 0; i < x.size(); ++i) sum -= mass[i] * gravity.dot(x[i]);
  return sum;
}

double DeformableBody::volume() const {
  double sum = 0;
  for (size_t t = 0; t < restMesh.tets.size(); ++t) sum += deformationGradient(t).determinant() * restVolumes[t];
  return sum;
}

double DeformableBody::maxPlasticStrain() const {
  double worst = 0;
  for (double e : equivalentPlasticStrain) worst = std::max(worst, e);
  return worst;
}

double DeformableBody::minCoordinate(int axis) const {
  double lo = 1e300;
  for (const Vec3& p : x) lo = std::min(lo, p[axis]);
  return lo;
}

double DeformableBody::maxCoordinate(int axis) const {
  double hi = -1e300;
  for (const Vec3& p : x) hi = std::max(hi, p[axis]);
  return hi;
}

double DeformableBody::extent(int axis) const { return maxCoordinate(axis) - minCoordinate(axis); }
}
