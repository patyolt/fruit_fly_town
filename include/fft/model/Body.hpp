#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
namespace fft {
using Vec3 = Eigen::Vector3d;

// One simulated object. Defaults apply when the scene JSON leaves a field out.
struct Body {
  std::string id;               // unique name, also used in the animation output
  std::string kind = "rigid";   // rigid | fruit | fly
  std::string shape = "sphere"; // sphere | box
  std::string material;         // optional name in Scene::materials

  Vec3 position = Vec3::Zero();                                   // m, centre of mass
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Vec3 velocity = Vec3::Zero();                                   // m/s
  Vec3 angular_velocity = Vec3::Zero();                           // rad/s

  Vec3 size = Vec3::Ones();     // m, full box dimensions (boxes only)
  double radius = .25;          // m (spheres only)
  double mass = 1;              // kg
  double friction = .5;         // kinetic (sliding) Coulomb coefficient mu_k
  double static_friction = .5;  // static (sticking) coefficient mu_s >= friction
  double restitution = .2;      // 0 = no bounce, 1 = perfectly elastic
  double rolling_resistance = 0; // rolling resistance coefficient c_rr (spheres; 0 = rolls freely)
  bool fixed = false;           // fixed bodies never move
  std::string bond_group;       // boxes of one group touching each other are bonded with mortar
                                // (Scene::bond_strength > 0, BondNetwork); empty: no bonds
  std::string fly_type = "thruster";  // flies only: thruster | drifter (FlyController)
  double spawn_time = 0;        // s: the body exists from this time on (Simulation); before it, it
                                // is out of the simulation like a removed one. 0: from the start
  bool super = false;           // fruit only: seen by every fly at any distance and always its
                                // target (FlyController); eaten whole by the first fly in reach,
                                // which grows to Scene::super_fly_radius (FruitInteraction)
  bool waiting = false;         // runtime only: a fly held until Scene::fly_start_time: out of the
                                // simulation like a removed body, but drawn where it starts
  bool removed = false;         // runtime only (not saved): an eaten fruit, out of the simulation:
                                // no gravity, motion or contacts, invisible to flies and the viewer
  bool soft = false;            // runtime only: the stand-in of a soft (FEM) fruit (SoftFruits):
                                // moved by its mesh, skipped by the rigid solver, seen by flies

  double inverseMass() const { return fixed ? 0 : 1 / mass; }
  Vec3 localInertia() const;               // principal moments about the body's own axes (kg m^2)
  Eigen::Matrix3d inverseInertia() const;  // world space

  // Is the world point p inside this sphere or box? Then `normal` is the outward surface
  // normal where p leaves the body fastest (a box: its nearest face) and `depth` how far
  // inside p is along it (m).
  bool contains(const Vec3& p, Vec3& normal, double& depth) const;
  // Axis-aligned bounding box of the sphere or the rotated box.
  void bounds(Vec3& lo, Vec3& hi) const;
};
}
