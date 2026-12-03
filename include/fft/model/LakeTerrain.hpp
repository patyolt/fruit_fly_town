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
  static Sample sample(double x, double y);
  static const std::vector<float>& heights();
  static std::vector<Fountain> inlets();
  static void seed(FluidSolver& solver);
  static void writeMesh(const std::string& path);
};
}
