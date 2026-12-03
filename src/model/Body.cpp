#include "fft/model/Body.hpp"
#include <cmath>
namespace fft {
// Principal moments of inertia about the body's own axes (uniform density).
Vec3 Body::localInertia() const {
  if (shape == "sphere") return Vec3::Constant(.4 * mass * radius * radius);  // 2/5 m r^2
  double x2 = size.x() * size.x(), y2 = size.y() * size.y(), z2 = size.z() * size.z();  // solid box
  return mass / 12 * Vec3(y2 + z2, x2 + z2, x2 + y2);
}

// World-space inverse inertia tensor: R * I_local^-1 * R^T. Fixed bodies cannot rotate.
Eigen::Matrix3d Body::inverseInertia() const {
  if (fixed) return Eigen::Matrix3d::Zero();
  Eigen::Matrix3d R = rotation.toRotationMatrix();
  return R * localInertia().cwiseInverse().asDiagonal() * R.transpose();
}

// (Moved here from DeformableContact.cpp so the rigid solver can use it too.)
bool Body::contains(const Vec3& p, Vec3& normal, double& depth) const {
  if (shape == "sphere") {
    Vec3 d = p - position;
    double distance = d.norm();
    if (distance >= radius) return false;
    normal = distance > 1e-12 ? Vec3(d / distance) : Vec3::UnitZ();
    depth = radius - distance;
    return true;
  }
  Eigen::Matrix3d R = rotation.toRotationMatrix();
  Vec3 local = R.transpose() * (p - position), half = size / 2;
  depth = 1e300;
  int axis = 0;
  for (int a = 0; a < 3; ++a) {
    double inside = half[a] - std::abs(local[a]);
    if (inside <= 0) return false;
    if (inside < depth) depth = inside, axis = a;
  }
  normal = R.col(axis) * (local[axis] >= 0 ? 1.0 : -1.0);
  return true;
}

void Body::bounds(Vec3& lo, Vec3& hi) const {
  Vec3 half = shape == "box" ? Vec3(rotation.toRotationMatrix().cwiseAbs() * (size / 2)) : Vec3::Constant(radius);
  lo = position - half, hi = position + half;
}
}
