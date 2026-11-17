#pragma once
#include "fft/model/Body.hpp"
namespace fft {
// A rigid rectangular plate with prescribed motion (NiftySim's analytic contact plate, e.g. the
// compression plates of mammography): corners a, b, c (the fourth is b + c - a). Its contact
// side is the one its normal n = (b - a) x (c - a) points to; a point is inside when it lies
// behind the plane within the rectangle (the paper's Algorithm 2). It moves with `velocity`
// and has infinite mass (it does not react).
struct ContactPlate {
  Vec3 a, b, c;
  Vec3 velocity = Vec3::Zero();

  Vec3 normal() const { return (b - a).cross(c - a).normalized(); }
  // Depth behind the plate (> 0) if the point is in contact, else false.
  bool inside(const Vec3& p, double& depth) const {
    Vec3 d = p - a, ab = b - a, ac = c - a;
    double behind = -d.dot(normal());
    if (behind <= 0) return false;
    double u = d.dot(ab), w = d.dot(ac);
    if (u < 0 || u > ab.squaredNorm() || w < 0 || w > ac.squaredNorm()) return false;
    depth = behind;
    return true;
  }
  void move(double dt) {
    a += dt * velocity, b += dt * velocity, c += dt * velocity;
  }
};
}
