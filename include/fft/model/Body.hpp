#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
namespace fft {
using Vec3 = Eigen::Vector3d;
struct Body {
  std::string id, kind = "rigid", shape = "sphere";  // kind: rigid|fruit|fly, shape: sphere|box
  std::string material;                              // optional key into Scene::materials
  Vec3 position = Vec3::Zero(), velocity = Vec3::Zero(), angular_velocity = Vec3::Zero();
  Vec3 size = Vec3::Ones();  // full box dimensions
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  double radius = .25, mass = 1, friction = .5, restitution = .2;
  bool fixed = false;
  double inverseMass() const { return fixed ? 0 : 1 / mass; }
  Eigen::Matrix3d inverseInertia() const;
};
}
