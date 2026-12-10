#pragma once
#include "fft/model/Scene.hpp"
#include <string>
#include <vector>

namespace fft {
// Collapsible village buildings and props, built like the TowerTown houses: every brick, stone
// and timber is a rigid box, all boxes of one building share a bond group, and the boxes that
// share a face (1 cm joints at most) are bonded with mortar (BondNetwork). A building stands as
// one stiff cluster and comes apart when its bonds break. Pitched roofs bond through faces only:
// roof strips turned about their long axis by the pitch touch their neighbours with their long
// narrow faces, gables (or truss posts) with their end faces, and purlins below them with their
// undersides. Geometry only: `bodies` turns a building into scene bodies.
//
// Local frame: z = 0 is the ground, +x the front (the door). Euler angles as TowerTown::Box:
// Rz(rotation.z) * Ry(rotation.y) * Rx(rotation.x).
class Village {
 public:
  enum class Kind {
    CrowStepCottage,    // brick cottage, crow-stepped gables, timber roof, chimney (variant 0..2)
    HalfTimberedHouse,  // two-storey timber frame with plastered brick infill (variant 0..2)
    StoneHut,           // ashlar bothy with a corbelled slab roof (variant 0..2)
    ShortTower,         // a TowerTown house with `parameter` (1 or 2, default 1) 4 m sections
    MarketHall,         // open hall: stone piers, timber trusses, plank roof, two stall tables
    Well,               // stone ring, two posts, crossbeam, small roof
    MarketStall,        // four posts, plank table, sloping plank canopy
    FootBridge,         // stone abutments (footing fixed), girders spanning `parameter` m (8..14, default 10), deck, handrails
    Fence,              // posts every ~2 m (footing fixed), two rails, `parameter` m long (default 8), along y
    LampPost            // stone footing (fixed), timber post, arm and lantern
  };
  enum Material { Brick, Wood, Stone };  // village_brick 1900, village_wood 700, village_stone 2500 kg/m^3
  struct Part {
    Vec3 centre, size, rotation;  // m, full box size, Euler angles (see above)
    int material;                 // Material
    std::string look;             // brick, plaster, timber, roof, stone, slab, lantern
    bool fixed = false;           // footing of a thin standing prop (anchored, its bonds still break)
  };
  // A place where a fruit sphere (radius ~0.2 m) rests stably: its centre, and the direction out
  // of the building (window sills, stall tables).
  struct Sill { Vec3 position, outward; };
  struct Building {
    std::vector<Part> parts;
    std::vector<Sill> sills;
    double halfX = 0, halfY = 0, height = 0;  // m: footprint half extents (local x, y), highest point
  };

  static Building make(Kind kind, int variant = 0, double parameter = 0);
  static Kind kind(const std::string& name);  // crow_step_cottage, half_timbered_house, ... (throws if unknown)
  static std::string name(Kind kind);
  static bool isHouse(Kind kind);             // houses (groups house<k>) or props (prop<k>)
  static const char* materialName(int material);  // village_brick, village_wood, village_stone

  // The building's parts as bodies, placed at `site` (local z = 0 at site.z) and turned by `yaw`
  // (rad) about z, all in bond group `group`, ids "<group>-<look>-<k>" (the look survives the
  // scene JSON; scripts/lake_render.py reads it). Masses from the material densities.
  static std::vector<Body> bodies(const Building& building, const std::string& group, const Vec3& site, double yaw);
  // Adds the three village materials to the scene (keeps existing ones of the same name).
  static void addMaterials(Scene& scene);
};
}
