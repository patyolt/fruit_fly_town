#include "fft/model/Body.hpp"
namespace fft {
// World-space inverse inertia tensor: R * I_local^-1 * R^T. Fixed bodies cannot rotate.
Eigen::Matrix3d Body::inverseInertia() const {
  if (fixed) return Eigen::Matrix3d::Zero();

  Vec3 localInertia;  // principal moments about the body's own axes
  if (shape == "sphere") {
    localInertia = Vec3::Constant(.4 * mass * radius * radius);  // 2/5 m r^2
  } else {  // solid box
    double x2 = size.x() * size.x(), y2 = size.y() * size.y(), z2 = size.z() * size.z();
    localInertia = mass / 12 * Vec3(y2 + z2, x2 + z2, x2 + y2);
  }

  Eigen::Matrix3d R = rotation.toRotationMatrix();
  return R * localInertia.cwiseInverse().asDiagonal() * R.transpose();
}
}
