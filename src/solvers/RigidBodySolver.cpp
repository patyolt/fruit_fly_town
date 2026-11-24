// Rigid bodies: sequential impulses with accumulated, clamped impulses (Catto 2005/2006), warm
// started from the previous step, and a split-impulse position correction. Theory, formulas
// and references: docs/RIGID_BODY.md.
#include "fft/solvers/RigidBodySolver.hpp"
#include "fft/solvers/BoxContact.hpp"
#include <algorithm>
#include <cmath>
#include <vector>
namespace fft {
namespace {

// Tuning constants (SI units), explained in docs/RIGID_BODY.md.
constexpr double kBounceSpeed = .01;  // m/s: slower impacts do not bounce (restitution off)
constexpr double kStickSpeed = .01;   // m/s: slower sliding counts as sticking (static friction)
constexpr double kSlop = 1e-4;        // m: overlap that is left alone so resting contacts persist
constexpr double kPushFactor = .2;    // fraction of the remaining overlap removed per step
constexpr double kMatchDistance = .02; // m: a contact this close to last step's is the same one
constexpr double kMatchNormal = .95;   // ... and its normal must be within ~18 degrees

// What the solver needs to know about one body during a step.
struct Solid {
  Body* body;
  double inverseMass;
  Eigen::Matrix3d inverseInertia;                   // world space, fixed during the step
  Vec3 pushVelocity = Vec3::Zero();                 // split impulse: pseudo-velocities that
  Vec3 pushAngularVelocity = Vec3::Zero();          // only move positions, then are dropped

  explicit Solid(Body& b) : body(&b), inverseMass(b.inverseMass()), inverseInertia(b.inverseInertia()) {}

  // Inverse of the mass "felt" when pushing at offset r along unit direction d:
  // 1/m + (r x d)^T I^-1 (r x d). Rotation makes the body feel lighter off-centre.
  double inverseMassAlong(const Vec3& r, const Vec3& d) const {
    Vec3 rd = r.cross(d);
    return inverseMass + rd.dot(inverseInertia * rd);
  }
  Vec3 velocityAt(const Vec3& r) const { return body->velocity + body->angular_velocity.cross(r); }
  Vec3 pushVelocityAt(const Vec3& r) const { return pushVelocity + pushAngularVelocity.cross(r); }
  void applyImpulse(const Vec3& r, const Vec3& impulse) {
    body->velocity += inverseMass * impulse;
    body->angular_velocity += inverseInertia * r.cross(impulse);
  }
  void applyAngularImpulse(const Vec3& angularImpulse) { body->angular_velocity += inverseInertia * angularImpulse; }
  void applyPushImpulse(const Vec3& r, const Vec3& impulse) {
    pushVelocity += inverseMass * impulse;
    pushAngularVelocity += inverseInertia * r.cross(impulse);
  }
};

// One contact point between solids a and b (index into the Solid list). Everything except
// the accumulated impulses is computed once, when the contact is found.
struct Contact {
  int a, b;
  Vec3 ra, rb;          // contact point minus each centre of mass
  Vec3 n;               // unit normal, from a towards b
  Vec3 t1, t2;          // unit tangents (t1 = sliding direction if sliding)
  double depth;         // overlap along n (m)
  double kn, kt1, kt2;  // effective inverse masses along n, t1, t2
  double bounceSpeed;   // separating speed restitution asks for (0: no bounce)
  double mu;            // friction coefficient now: static while sticking, else kinetic
  double kineticMu;     // a sticking contact that needs more than mu_s * normal impulse slides
  bool remembered = false;  // existed last step (warm started): its normal impulse is reliable
  double rollingArm;    // rolling resistance c_rr * rolling radius: max torque per normal impulse (0: off)
  double kr1, kr2;      // inverse angular "mass" of the pair about t1, t2
  double normalImpulse = 0, tangentImpulse1 = 0, tangentImpulse2 = 0, pushImpulse = 0;  // accumulated
  double rollingImpulse1 = 0, rollingImpulse2 = 0;  // accumulated angular impulse about t1, t2
};

// Velocity of b's material point at the contact relative to a's.
Vec3 relativeVelocity(const std::vector<Solid>& solids, const Contact& c) {
  return solids[c.b].velocityAt(c.rb) - solids[c.a].velocityAt(c.ra);
}
void applyImpulse(std::vector<Solid>& solids, const Contact& c, const Vec3& impulse) {  // +impulse on b
  solids[c.a].applyImpulse(c.ra, -impulse);
  solids[c.b].applyImpulse(c.rb, impulse);
}

// Create a contact at world point p. Called before gravity is added, so the approach speed
// measured here is the speed of the impact itself and not this step's gravity kick.
void addContact(std::vector<Contact>& contacts, const std::vector<Solid>& solids, int a, int b, const Vec3& p,
                const Vec3& n, double depth, bool bodyValuesOnly = false) {
  const Solid &A = solids[a], &B = solids[b];
  Contact c;
  c.a = a, c.b = b, c.n = n, c.depth = depth;
  c.ra = p - A.body->position;
  c.rb = p - B.body->position;
  c.kn = A.inverseMassAlong(c.ra, n) + B.inverseMassAlong(c.rb, n);
  if (!(c.kn > 0)) return;  // two fixed bodies

  // Material of the pair: geometric means. A ground without a ground material takes b's values.
  const Body &x = bodyValuesOnly ? *B.body : *A.body, &y = *B.body;
  double restitution = std::sqrt(x.restitution * y.restitution);
  double staticFriction = std::sqrt(x.static_friction * y.static_friction);
  double kineticFriction = std::sqrt(x.friction * y.friction);

  Vec3 v = B.velocityAt(c.rb) - A.velocityAt(c.ra);
  double normalSpeed = v.dot(n);
  c.bounceSpeed = normalSpeed < -kBounceSpeed ? -restitution * normalSpeed : 0;

  Vec3 slide = v - normalSpeed * n;
  double slideSpeed = slide.norm();
  bool sticking = slideSpeed < kStickSpeed;
  c.mu = sticking ? staticFriction : kineticFriction;
  c.kineticMu = kineticFriction;
  c.t1 = sticking ? n.unitOrthogonal() : Vec3(slide / slideSpeed);
  c.t2 = n.cross(c.t1);
  c.kt1 = A.inverseMassAlong(c.ra, c.t1) + B.inverseMassAlong(c.rb, c.t1);
  c.kt2 = A.inverseMassAlong(c.ra, c.t2) + B.inverseMassAlong(c.rb, c.t2);

  // Rolling resistance (only where a sphere rolls): a torque against the relative rolling
  // speed of at most c_rr * R * normal impulse. R is the sphere's radius, or for two spheres
  // the effective radius Ra Rb / (Ra + Rb). Boxes and the ground count as flat (R = 0).
  double Ra = A.body->shape == "sphere" ? A.body->radius : 0, Rb = B.body->shape == "sphere" ? B.body->radius : 0;
  double rollingRadius = Ra > 0 && Rb > 0 ? Ra * Rb / (Ra + Rb) : std::max(Ra, Rb);
  c.rollingArm = std::sqrt(x.rolling_resistance * y.rolling_resistance) * rollingRadius;
  Eigen::Matrix3d K = A.inverseInertia + B.inverseInertia;
  c.kr1 = c.t1.dot(K * c.t1);
  c.kr2 = c.t2.dot(K * c.t2);
  if (!(c.kr1 > 0 && c.kr2 > 0)) c.rollingArm = 0;
  contacts.push_back(c);
}

// Offsets from the centre to the points that can touch the ground: the bottom of a sphere,
// or the 8 corners of a box (bit 0/1/2 of the index picks -/+ along the box's x/y/z axis).
std::vector<Vec3> contactOffsets(const Body& b) {
  if (b.shape != "box") return {Vec3(0, 0, -b.radius)};
  Eigen::Matrix3d R = b.rotation.toRotationMatrix();
  std::vector<Vec3> corners;
  for (int i = 0; i < 8; ++i)
    corners.push_back(R * Vec3((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1).cwiseProduct(b.size / 2));
  return corners;
}

// Sphere s against box x: the point of the box closest to the sphere's centre.
void sphereBox(std::vector<Contact>& contacts, const std::vector<Solid>& solids, int s, int x) {
  const Body &sphere = *solids[s].body, &box = *solids[x].body;
  Eigen::Matrix3d R = box.rotation.toRotationMatrix();
  Vec3 local = R.transpose() * (sphere.position - box.position), half = box.size / 2;
  Vec3 closest = local.cwiseMax(-half).cwiseMin(half);
  Vec3 offset = local - closest, normal;
  double depth;
  if (offset.squaredNorm() > 0) {  // centre outside the box
    double distance = offset.norm();
    if (distance >= sphere.radius) return;
    normal = R * offset / distance;
    depth = sphere.radius - distance;
  } else {  // centre inside the box: leave through the nearest face
    box.contains(sphere.position, normal, depth);
    closest = R.transpose() * (sphere.position + depth * normal - box.position);
    depth += sphere.radius;
  }
  addContact(contacts, solids, x, s, box.position + R * closest, normal, depth);
}

// All contacts at the start of the step. The ground is the last Solid.
std::vector<Contact> findContacts(const Scene& s, const std::vector<Solid>& solids) {
  std::vector<Contact> contacts;
  int ground = int(s.bodies.size());
  bool groundHasMaterial = !s.ground_material.empty();
  for (int i = 0; i < ground; ++i) {
    const Body& b = s.bodies[i];
    if (b.fixed) continue;
    for (const Vec3& r : contactOffsets(b)) {
      double depth = s.ground_z - (b.position.z() + r.z());
      if (depth > 0) addContact(contacts, solids, ground, i, b.position + r, Vec3::UnitZ(), depth, !groundHasMaterial);
    }
  }
  auto reach = [](const Body& x) { return x.shape == "box" ? x.size.norm() / 2 : x.radius; };
  for (int i = 0; i < ground; ++i)
    for (int k = i + 1; k < ground; ++k) {
      const Body &a = s.bodies[i], &b = s.bodies[k];
      if ((a.fixed && b.fixed) || (a.position - b.position).norm() >= reach(a) + reach(b)) continue;
      bool aBox = a.shape == "box", bBox = b.shape == "box";
      if (aBox && bBox) {
        for (const ContactPoint& c : boxBoxContacts(a, b)) addContact(contacts, solids, i, k, c.point, c.normal, c.depth);
      } else if (aBox || bBox) {
        aBox ? sphereBox(contacts, solids, k, i) : sphereBox(contacts, solids, i, k);
      } else {
        Vec3 d = b.position - a.position;
        double distance = d.norm(), depth = a.radius + b.radius - distance;
        if (depth <= 0) continue;
        Vec3 n = distance > 1e-9 ? Vec3(d / distance) : Vec3::UnitX();
        addContact(contacts, solids, i, k, a.position + n * (a.radius - depth / 2), n, depth);
      }
    }
  return contacts;
}

// One Gauss-Seidel update of one contact's velocities. Friction first, the normal last,
// because not penetrating matters more than friction.
void solveVelocity(std::vector<Solid>& solids, Contact& c) {
  // Friction: the impulse that would stop sliding, added to the running total, which must stay
  // inside the friction disk |total| <= mu * normal impulse (Coulomb).
  Vec3 v = relativeVelocity(solids, c);
  Eigen::Vector2d old(c.tangentImpulse1, c.tangentImpulse2);
  Eigen::Vector2d total = old - Eigen::Vector2d(v.dot(c.t1) / c.kt1, v.dot(c.t2) / c.kt2);
  double limit = c.mu * c.normalImpulse;
  if (total.norm() > limit) {
    // Static friction is not enough: the contact starts sliding. Only a remembered contact may
    // decide this; a new one's normal impulse is still building up during the iterations.
    if (c.mu > c.kineticMu && c.remembered) {
      c.mu = c.kineticMu;
      limit = c.mu * c.normalImpulse;
    }
    total *= limit / total.norm();
  }
  applyImpulse(solids, c, (total.x() - old.x()) * c.t1 + (total.y() - old.y()) * c.t2);
  c.tangentImpulse1 = total.x(), c.tangentImpulse2 = total.y();

  // Rolling resistance: the angular impulse that would stop the relative rolling, its total
  // clamped to the disk |total| <= c_rr R * normal impulse. Skipped entirely when off.
  if (c.rollingArm > 0) {
    Vec3 w = solids[c.b].body->angular_velocity - solids[c.a].body->angular_velocity;
    Eigen::Vector2d oldRoll(c.rollingImpulse1, c.rollingImpulse2);
    Eigen::Vector2d roll = oldRoll - Eigen::Vector2d(w.dot(c.t1) / c.kr1, w.dot(c.t2) / c.kr2);
    double rollLimit = c.rollingArm * c.normalImpulse;
    if (roll.norm() > rollLimit) roll *= rollLimit / roll.norm();
    Vec3 angular = (roll.x() - oldRoll.x()) * c.t1 + (roll.y() - oldRoll.y()) * c.t2;
    solids[c.a].applyAngularImpulse(-angular);
    solids[c.b].applyAngularImpulse(angular);
    c.rollingImpulse1 = roll.x(), c.rollingImpulse2 = roll.y();
  }

  // Normal: reach the target separating speed; the running total may only push (>= 0).
  double normalSpeed = relativeVelocity(solids, c).dot(c.n);
  double normalTotal = std::max(c.normalImpulse + (c.bounceSpeed - normalSpeed) / c.kn, 0.);
  applyImpulse(solids, c, (normalTotal - c.normalImpulse) * c.n);
  c.normalImpulse = normalTotal;
}

// Split impulse: the same normal update on the pseudo-velocities, aiming at a separating
// speed that removes kPushFactor of the overlap (beyond kSlop) in this step.
void solvePush(std::vector<Solid>& solids, Contact& c, double dt) {
  Solid &A = solids[c.a], &B = solids[c.b];
  double pushSpeed = (B.pushVelocityAt(c.rb) - A.pushVelocityAt(c.ra)).dot(c.n);
  double target = kPushFactor * std::max(c.depth - kSlop, 0.) / dt;
  double total = std::max(c.pushImpulse + (target - pushSpeed) / c.kn, 0.);
  A.applyPushImpulse(c.ra, -(total - c.pushImpulse) * c.n);
  B.applyPushImpulse(c.rb, (total - c.pushImpulse) * c.n);
  c.pushImpulse = total;
}

// Key of a contact's body pair in the memory ("" = ground, which is always body a).
std::pair<std::string, std::string> pairKey(const std::vector<Solid>& solids, const Contact& c) {
  return {solids[c.a].body->id, solids[c.b].body->id};
}

// Symplectic Euler position update with the new velocity plus the push pseudo-velocity.
void integratePosition(const Solid& x, double dt) {
  Body& b = *x.body;
  b.position += (b.velocity + x.pushVelocity) * dt;
  Vec3 w = b.angular_velocity + x.pushAngularVelocity;
  double spin = w.norm();
  if (spin > 1e-12) b.rotation = (Eigen::Quaterniond(Eigen::AngleAxisd(spin * dt, w / spin)) * b.rotation).normalized();
}
}  // namespace

void RigidBodySolver::step(Scene& s, double dt) {
  Body ground;  // the plane z = ground_z as an immovable body (fixed: zero inverse mass)
  ground.id = "";
  ground.shape = "box";  // flat: no rolling radius
  ground.fixed = true;
  ground.position = Vec3(0, 0, s.ground_z);
  if (!s.ground_material.empty()) {  // the ground's own coefficients (else: each body's)
    const auto& m = std::get<RigidMaterial>(s.materials.at(s.ground_material));
    ground.friction = m.friction, ground.static_friction = m.static_friction, ground.restitution = m.restitution;
    ground.rolling_resistance = m.rolling_resistance;
  }
  std::vector<Solid> solids(s.bodies.begin(), s.bodies.end());
  solids.emplace_back(ground);

  std::vector<Contact> contacts = findContacts(s, solids);  // 1. contacts (before gravity)

  // Warm starting: a contact that existed last step (same bodies, point within kMatchDistance
  // where body b carried it, similar normal) starts from last step's impulses.
  for (Contact& c : contacts) {
    auto found = remembered.find(pairKey(solids, c));
    if (found == remembered.end()) continue;
    const Body& b = *solids[c.b].body;
    Vec3 point = b.position + c.rb;
    const Memory* best = nullptr;
    double bestDistance = kMatchDistance;
    for (const Memory& m : found->second) {
      double distance = (b.position + b.rotation * m.localPoint - point).norm();
      if (distance < bestDistance && m.normal.dot(c.n) > kMatchNormal) best = &m, bestDistance = distance;
    }
    if (!best) continue;
    c.remembered = true;
    c.normalImpulse = best->normalImpulse;
    c.tangentImpulse1 = best->tangentImpulse.dot(c.t1);  // last friction impulse, projected
    c.tangentImpulse2 = best->tangentImpulse.dot(c.t2);  // onto this step's tangent plane
    if (c.rollingArm > 0) c.rollingImpulse1 = best->rollingImpulse.dot(c.t1), c.rollingImpulse2 = best->rollingImpulse.dot(c.t2);
  }

  for (auto& b : s.bodies)                                   // 2. gravity
    if (!b.fixed) b.velocity += s.gravity * dt;
  for (const Contact& c : contacts) {                        // 3. velocity impulses: apply the
    applyImpulse(solids, c, c.normalImpulse * c.n + c.tangentImpulse1 * c.t1 + c.tangentImpulse2 * c.t2);
    Vec3 rolling = c.rollingImpulse1 * c.t1 + c.rollingImpulse2 * c.t2;
    solids[c.a].applyAngularImpulse(-rolling);
    solids[c.b].applyAngularImpulse(rolling);
  }
  for (int i = 0; i < s.solver_iterations; ++i)              //    warm start, then iterate
    for (Contact& c : contacts) solveVelocity(solids, c);
  for (int i = 0; i < s.solver_iterations; ++i)              // 4. overlap removal
    for (Contact& c : contacts) solvePush(solids, c, dt);

  remembered.clear();  // remember this step's impulses for the next step
  for (const Contact& c : contacts) {
    const Body& b = *solids[c.b].body;
    remembered[pairKey(solids, c)].push_back({b.rotation.inverse() * c.rb, c.n,
                                              c.tangentImpulse1 * c.t1 + c.tangentImpulse2 * c.t2,
                                              c.rollingImpulse1 * c.t1 + c.rollingImpulse2 * c.t2, c.normalImpulse});
  }

  for (size_t i = 0; i < s.bodies.size(); ++i)               // 5. positions
    if (!s.bodies[i].fixed) integratePosition(solids[i], dt);
}
}
