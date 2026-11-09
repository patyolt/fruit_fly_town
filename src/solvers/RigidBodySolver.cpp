#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {

// Apply impulse j at offset r from the body's centre of mass.
void applyImpulse(Body& b, const Vec3& r, const Vec3& j) {
  b.velocity += b.inverseMass() * j;
  b.angular_velocity += b.inverseInertia() * r.cross(j);
}

// Effective inverse mass of the body at offset r along direction d.
double inverseMassAlong(const Body& b, const Vec3& r, const Vec3& d) {
  return b.inverseMass() + d.dot((b.inverseInertia() * r.cross(d)).cross(r));
}

// Gravity, then explicit position and rotation update.
void integrate(Body& b, const Vec3& gravity, double dt) {
  b.velocity += gravity * dt;
  b.position += b.velocity * dt;
  double spin = b.angular_velocity.norm();
  if (spin > 1e-12) {
    Eigen::Quaterniond turn(Eigen::AngleAxisd(spin * dt, b.angular_velocity / spin));
    b.rotation = (turn * b.rotation).normalized();
  }
}

// Offset from the centre to the body's lowest point: bottom of a sphere, or the
// lowest corner of a box. This single point is the whole ground contact for now.
Vec3 lowestPointOffset(const Body& b) {
  if (b.shape != "box") return Vec3(0, 0, -b.radius);
  Eigen::Matrix3d R = b.rotation.toRotationMatrix();
  Vec3 corner;
  for (int axis = 0; axis < 3; ++axis) corner[axis] = (R(2, axis) >= 0 ? -1 : 1) * b.size[axis] / 2;
  return R * corner;
}

// Push the body out of the ground, then apply a normal (bounce) and a friction impulse.
void resolveGroundContact(Body& b, double ground_z) {
  Vec3 r = lowestPointOffset(b);
  double penetration = ground_z - (b.position.z() + r.z());
  if (penetration <= 0) return;
  b.position.z() += penetration;

  const Vec3 n = Vec3::UnitZ();
  double normalSpeed = (b.velocity + b.angular_velocity.cross(r)).dot(n);
  if (!(normalSpeed < 0)) return;  // already separating

  // Bounce only on real impacts; slow contacts come to rest instead of jittering.
  double restitution = normalSpeed < -.2 ? b.restitution : 0;
  double j = -(1 + restitution) * normalSpeed / inverseMassAlong(b, r, n);
  applyImpulse(b, r, j * n);

  // Coulomb friction: oppose sliding, at most friction * normal impulse.
  Vec3 v = b.velocity + b.angular_velocity.cross(r);
  Vec3 tangent = v - v.dot(n) * n;
  double slideSpeed = tangent.norm();
  if (!(slideSpeed > 1e-10)) return;
  tangent /= slideSpeed;
  double frictionImpulse = std::min(b.friction * j, slideSpeed / inverseMassAlong(b, r, tangent));
  applyImpulse(b, r, -frictionImpulse * tangent);
}

// Separate two overlapping spheres and apply a normal impulse (no friction yet).
void resolveSpherePair(Body& a, Body& b) {
  double totalInverseMass = a.inverseMass() + b.inverseMass();
  if (totalInverseMass == 0) return;  // both fixed

  Vec3 d = b.position - a.position;
  double dist = d.norm();
  double overlap = a.radius + b.radius - dist;
  if (overlap <= 0) return;
  Vec3 n = dist > 1e-9 ? Vec3(d / dist) : Vec3::UnitX();

  // Move apart in proportion to inverse mass, leaving a tiny overlap for stability.
  double push = std::max(0., overlap - 1e-5);
  a.position -= n * (push * a.inverseMass() / totalInverseMass);
  b.position += n * (push * b.inverseMass() / totalInverseMass);

  double approachSpeed = (b.velocity - a.velocity).dot(n);
  if (!(approachSpeed < 0)) return;
  double j = -(1 + std::min(a.restitution, b.restitution)) * approachSpeed / totalInverseMass;
  a.velocity -= a.inverseMass() * j * n;
  b.velocity += b.inverseMass() * j * n;
}
}  // namespace

void RigidBodySolver::step(Scene& s, double dt) const {
  for (auto& b : s.bodies) {
    if (b.fixed) continue;
    integrate(b, s.gravity, dt);
    resolveGroundContact(b, s.ground_z);
  }

  // Sphere-sphere contacts, repeated so chains of contacts settle.
  // TODO (milestone): box-box and sphere-box contacts, manifolds, friction.
  for (int iteration = 0; iteration < s.solver_iterations; ++iteration)
    for (size_t i = 0; i < s.bodies.size(); ++i)
      for (size_t k = i + 1; k < s.bodies.size(); ++k)
        if (s.bodies[i].shape == "sphere" && s.bodies[k].shape == "sphere") resolveSpherePair(s.bodies[i], s.bodies[k]);
}
}
