#pragma once
#include "fft/model/Scene.hpp"
#include <string>
namespace fft {
// module: all | rigid | fly | fruit | fluid | deformable. Rigid motion always runs;
// fly/fruit add their engine on top so each can be tested on its own.
class Simulation {
 public:
  explicit Simulation(Scene scene, std::string module = "all");
  void advance(double duration);  // fixed substeps of at most world.timestep
  Scene world;
  std::string module;
};
}
