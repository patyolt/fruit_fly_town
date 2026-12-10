#pragma once
#include "fft/materials/FluidMaterial.hpp"
#include "fft/model/Body.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include <nlohmann/json.hpp>
#include <vector>
namespace fft {

// The fountain jet: released water leaves the nozzle at `speed` along `direction`.
struct Fountain {
  bool enabled = true;
  Vec3 nozzle{0, 0, .45};
  Vec3 direction{0, 0, 1};
  double speed = 2.5;     // m/s
  double radius = .08;    // m, radius of the jet
  // > 0: a rectangular outlet instead of a disc, 2*halfWidth wide (horizontal,
  // across `direction`) and 2*radius tall. Used for the showcase river heads.
  double halfWidth = 0;   // m
};

// A kinematic body is not moved by forces: it moves with `velocity` until time `until`, then
// stays where it is. It still pushes the water, and the water's force on it is measured.
struct Kinematic {
  bool enabled = false;
  Vec3 velocity = Vec3::Zero();
  double until = 0;  // s
};

// A fluid scene for fft_fluid and fft_fluid_render (format: docs/INTERFACES.md).
struct FluidScene {
  int fps = 30;                 // display frames per second
  double timestep = 1.0 / 240;  // s, every physics step has exactly this length
  Vec3 gravity{0, 0, -9.81};
  double groundZ = 0;
  double removeWaterBeyond = -1;  // m outside the basin (sideways); < 0: off. See FluidSolver::removeWaterBeyond
  FluidMaterial material;
  FluidSolver::Tuning tuning;
  FluidSolver::Spray spray;      // breakup into spray and mist (off unless the scene enables it)
  long spraySlots = -1;          // free slots for splitting; < 0: as many as water particles
  std::vector<SolidBox> solids;  // the basin
  bool hasDrain = false;
  SolidBox drain;                // water entering this region leaves the pool
  Vec3 waterMin, waterMax;       // block of still water at the start
  Fountain fountain;
  double lakeJetScale = 1;       // showcase only: factor on the lake jets' nozzle speeds (SceneWater)
  double lakeJetRing = 1;        // showcase only: factor on the lake's ring radius (ring speed by its sqrt)
  double lakeJetRingSpeed = 1;   // showcase only: extra factor on the ring jets' speed only
  std::vector<Body> bodies;      // rigid spheres in the water
  std::vector<Kinematic> motion; // one per body

  // The files it was read from, kept so a saved run can store its exact input.
  nlohmann::json source, basinSource;
};
}
