#pragma once
#include "fft/model/Body.hpp"
namespace fft {
// A solid axis-aligned box that water and deformable bodies cannot enter, e.g. the floor or a
// wall of the basin, or a building.
struct SolidBox {
  Vec3 min, max;
};
}
