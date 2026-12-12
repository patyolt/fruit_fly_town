#pragma once
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/RigidMaterial.hpp"
#include "fft/model/Body.hpp"
#include "fft/model/FluidScene.hpp"
#include <array>
#include <map>
#include <optional>
#include <variant>
#include <vector>
namespace fft {
using Material = std::variant<RigidMaterial, FluidMaterial, DeformableMaterial>;

// Everything a simulation needs. Values below are only defaults: the scene JSON
// overrides any field it contains (see parseScene in src/io/SceneIO.cpp).
struct Scene {
  // Time
  int frames = 120;              // output frames, frame 1 = start state
  int fps = 30;                  // output frames per second (only decides which steps are shown)
  double timestep = 1.0 / 120;   // s, every physics step has exactly this length

  // World
  Vec3 gravity{0, 0, -9.81};     // m/s^2
  double ground_z = 0;           // m, height of the infinite ground plane
  int solver_iterations = 8;     // rigid contact solver passes (Gauss-Seidel) per step
  std::string ground_material;   // RIGID material of the ground; empty: a body on the ground
                                 // uses its own friction and restitution
  bool sleeping = false;         // rigid islands at rest freeze until something touches them
  int rigid_substeps = 1;        // rigid steps per scene step (stiff brick piles under a coarse water step)
  double bond_strength = 0;      // N: shear/tension one mortar bond holds (Body::bond_group); 0 = no bonds

  // Flies and fruit
  bool enable_fly = true;
  // Fly thrust as multiples of the fly's weight (m * 9.81 N); docs/FLIES.md.
  double drifter_thrust = 2;          // drifter: maximum continuous force
  double drifter_damping = .3;        // drifter: PID damping ratio (1: no overshoot; lower: more drift, faster)
  double thruster_min_thrust = 2;     // thruster: weakest flap
  double thruster_max_thrust = 8;     // thruster: strongest flap
  double thruster_flap_interval = .25;  // s, thruster: earliest time between two flaps
  double fly_vision_range = 8;   // m, fruit further away is invisible
  double fly_clear_range = 1;    // m, fruit this close is seen exactly
  double fly_vision_noise = .15; // m of position noise per m beyond the clear range
  bool enable_biting = true;
  double bite_rate = .06;        // m/s, fruit radius lost while bitten
  double bite_distance = .15;    // m, extra reach beyond fruit + fly radius
  double super_fly_radius = 2;   // m, a fly that ate a super fruit (Body::super) grows to this
  double fly_start_time = 0;     // s: until then the flies wait where they start (drawn, but out of
                                 // the simulation: Body::waiting), e.g. while the water settles

  // Soft fruit: a body of kind "fruit" whose material is DEFORMABLE is a tet-mesh ball
  // (TetMesh::sphere(radius, refinement, layers)) stepped by FEM (SoftFruits).
  int fruit_mesh_refinement = 1;
  int fruit_mesh_layers = 3;

  // Water: a basin with water and a fountain (the fluid-scene format of fft_fluid, see
  // docs/INTERFACES.md), coupled with the rigid bodies near it and the soft fruit. Its time
  // settings and gravity are the scene's. Empty: no water.
  std::optional<FluidScene> water;
  bool lakeTerrain = false;     // the four-rivers showcase terrain: water and rigid bodies collide with it
  // Paved roads (scene key "roads"): polylines of (x, y) points, drawn as pavement by the
  // showcase renderer; the terrain's boulders keep clear of them. No effect on the physics.
  struct Road {
    std::vector<std::array<double, 2>> points;
    double width = 3.5;  // m
  };
  std::vector<Road> roads;
  bool water_on_gpu = true;  // when CUDA and an NVIDIA GPU are available

  std::map<std::string, Material> materials;  // by name, referenced from Body::material
  std::vector<Body> bodies;

  void validate() const;  // throws std::runtime_error with a readable message

  // Does any body use a material of type M (e.g. FluidMaterial)?
  template <class M>
  bool uses() const {
    for (const auto& b : bodies) {
      auto it = materials.find(b.material);
      if (it != materials.end() && std::holds_alternative<M>(it->second)) return true;
    }
    return false;
  }
};
}
