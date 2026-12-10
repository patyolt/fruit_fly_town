#pragma once
#include "fft/model/LakeTerrain.hpp"
#include <array>

namespace fft {
// Stackable box geometry; does not create or step rigid bodies. Euler angles use Rz(rz)*Ry(ry)*Rx(rx).
class TowerTown {
 public:
  struct Tower { double x, y, z, yaw; int sections; double height; };
  struct Box { Vec3 centre, size, rotation; };
  struct Parts { std::vector<Box> bricks, timber; };
  TowerTown();
  // One tower's parts (world space) at t.x, t.y, t.z, turned by t.yaw, with t.sections
  // 4 m sections and the timber crown; the constructor builds the seven towers with it.
  static Parts build(const Tower& t);
  // World-space parts, in the same order and format as the town arrays.
  Parts partsForTower(size_t index) const;
  std::array<Tower,7> towers;
  std::vector<Box> bricks, timber;
  void write(const std::string& path) const;
 private:
  std::array<std::array<size_t,2>,7> brickRanges_{}, timberRanges_{};
};
}
