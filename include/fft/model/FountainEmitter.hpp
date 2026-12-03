#pragma once
#include "fft/model/FluidScene.hpp"
#include <vector>
namespace fft {

// The pump: water that has left the pool through the drain comes back out of the nozzle.
// A disc of particles is released each time the previous disc has moved one spacing, so
// neighbouring discs start exactly at the rest spacing. A disc is only released when enough
// drained water is waiting, so no water is ever created or destroyed.
class FountainEmitter {
 public:
  FountainEmitter(const Fountain& fountain, double spacing);
  void update(FluidSolver& solver, double dt);
  bool& enabled() { return fountain.enabled; }
  size_t discSize() const { return disc.size(); }  // particles released at once
  double rate() const { return fountain.enabled ? disc.size() * fountain.speed / spacing : 0; }  // particles/s

 private:
  Fountain fountain;
  double spacing;
  std::vector<Vec3> disc;  // particle offsets across the jet
  double sinceLastDisc = 0;
};
}
