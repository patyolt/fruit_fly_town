#include "fft/interactions/DeformableContact.hpp"
#include <cmath>
#include <limits>
namespace fft {

namespace {
// Normal and depth of a point inside a rigid body (false if outside). Box: the nearest face.
bool insideRigid(const Body& b, const Vec3& p, Vec3& normal, double& depth) {
  if (b.shape == "sphere") {
    Vec3 d = p - b.position;
    double distance = d.norm();
    if (distance >= b.radius) return false;
    normal = distance > 1e-12 ? Vec3(d / distance) : Vec3::UnitZ();
    depth = b.radius - distance;
    return true;
  }
  Eigen::Matrix3d R = b.rotation.toRotationMatrix();
  Vec3 local = R.transpose() * (p - b.position), half = b.size / 2;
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

// Static box: leave through the nearest face.
bool insideBox(const SolidBox& box, const Vec3& p, Vec3& normal, double& depth) {
  if (!((p.array() > box.min.array()).all() && (p.array() < box.max.array()).all())) return false;
  depth = 1e300;
  for (int a = 0; a < 3; ++a) {
    if (p[a] - box.min[a] < depth) depth = p[a] - box.min[a], normal = -Vec3::Unit(a);
    if (box.max[a] - p[a] < depth) depth = box.max[a] - p[a], normal = Vec3::Unit(a);
  }
  return true;
}
}  // namespace

DeformableContact::DeformableContact(double ground, const std::vector<SolidBox>& boxes, std::vector<Body>& bodies,
                                     bool verticalGuide, const std::vector<ContactPlate>& contactPlates)
    : groundZ(ground), solids(boxes), rigid(bodies), guided(verticalGuide), plates(contactPlates) {}

bool DeformableContact::find(const Vec3& p, Hit& hit) const {
  bool found = false;
  auto consider = [&](const Vec3& normal, double depth, const Vec3& velocity, int index, int plate) {
    if (found && depth <= hit.depth) return;
    hit = {normal, depth, velocity, index, plate};
    found = true;
  };
  if (p.z() < groundZ) consider(Vec3::UnitZ(), groundZ - p.z(), Vec3::Zero(), -1, -1);
  Vec3 normal;
  double depth;
  for (const SolidBox& box : solids)
    if (insideBox(box, p, normal, depth)) consider(normal, depth, Vec3::Zero(), -1, -1);
  for (size_t k = 0; k < plates.size(); ++k)
    if (plates[k].inside(p, depth)) consider(plates[k].normal(), depth, plates[k].velocity, -1, int(k));
  for (size_t k = 0; k < rigid.size(); ++k) {
    const Body& b = rigid[k];
    if (!insideRigid(b, p, normal, depth)) continue;
    Vec3 velocity = b.fixed ? Vec3::Zero() : Vec3(b.velocity + b.angular_velocity.cross(p - b.position));
    consider(normal, depth, velocity, int(k), -1);
  }
  return found;
}

double DeformableContact::massAlongNormal(const Hit& hit, const Vec3& point) const {
  if (hit.rigid < 0) return std::numeric_limits<double>::infinity();
  const Body& b = rigid[hit.rigid];
  if (b.fixed) return std::numeric_limits<double>::infinity();
  const Vec3& n = hit.normal;
  double inverse = guided ? b.inverseMass() * n.z() * n.z()
                          : b.inverseMass() + n.dot((b.inverseInertia() * (point - b.position).cross(n)).cross(point - b.position));
  return inverse > 0 ? 1 / inverse : std::numeric_limits<double>::infinity();
}

void DeformableContact::react(const Hit& hit, const Vec3& point, const Vec3& impulse) {
  if (hit.plate >= 0) {
    fromPlates += impulse;
    return;
  }
  if (hit.rigid < 0 || rigid[hit.rigid].fixed) {
    (hit.rigid < 0 ? fromStatic : fromRigid) += impulse;
    return;
  }
  fromRigid += impulse;
  Body& b = rigid[hit.rigid];
  if (guided) {
    b.velocity.z() -= b.inverseMass() * impulse.z();
    return;
  }
  b.velocity -= b.inverseMass() * impulse;
  b.angular_velocity -= b.inverseInertia() * (point - b.position).cross(impulse);
}
}
