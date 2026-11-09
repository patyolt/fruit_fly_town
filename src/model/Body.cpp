#include "fft/model/Body.hpp"
namespace fft {
Eigen::Matrix3d Body::inverseInertia() const {
  if(fixed) return Eigen::Matrix3d::Zero();
  Vec3 inertia;
  if(shape=="sphere") inertia=Vec3::Constant(.4*mass*radius*radius);
  else inertia=mass/12*Vec3(size.y()*size.y()+size.z()*size.z(),size.x()*size.x()+size.z()*size.z(),size.x()*size.x()+size.y()*size.y());
  auto R=rotation.toRotationMatrix();
  return R*inertia.cwiseInverse().asDiagonal()*R.transpose();
}
}
