#pragma once
#include "fft/model/FluidScene.hpp"

namespace fft {
// The showcase catchment, in metres, centred on the lake. Sampled once for
// collision, the editor and the Blender mesh exported with a run.
class LakeTerrain {
 public:
  static constexpr int width = 441;
  static constexpr double radius = 110, cell = .5;
  enum Cover { Grass, Mud, Moss, Rock };
  struct Sample {
    double bed, surface;
    Vec3 velocity;
    Cover cover;
  };
  struct Boulder {
    double x, y, z0, a, b, c, yaw;
    int kind;  // 0 waterside, 1 hillside; yaw in radians, lengths in metres.
  };
  // Configure once, before sampling or requesting inlets/cached geometry.
  // A different value after first use throws std::logic_error; range: 6..20 m.
  static void setWaterfallDrop(double metres);
  static double waterfallDrop();
  static const std::vector<Boulder>& rocks();
  static Sample sample(double x, double y);
  static const std::vector<float>& heights();
  // Height of the collision mesh (the triangles of heights(), southwest-northeast diagonals)
  // at (x, y), and its upward unit normal there. Outside the grid: the nearest edge cell.
  static double surfaceAt(double x, double y, Vec3& normal);
  static std::vector<Fountain> inlets();
  static void seed(FluidSolver& solver);
  static void writeMesh(const std::string& path);
};
}
