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
  // Horizontal scale of the central lake (same 7 m depth and drain pit); the
  // rivers reach the smaller shore, the freed ring is flat dry ground. Range 0.4..1.
  static void setLakeScale(double scale);
  static double lakeScale();
  // A level site (village building): the rectangle |u| <= halfX, |v| <= halfY in the frame
  // turned by yaw (rad) about (x, y) is flattened to one height z, joined to the ground by a
  // smooth apron (m). z: the mean dry ground height over the rectangle, or for a `bank` pad
  // (a bridge abutment) its highest point. Pads sharing a group >= 0 or overlapping rectangles
  // share one z (the highest if one is a bank pad, else the area-weighted mean).
  // Pads never touch wet cells, fade out within 1 m of water (bank pads 0.5 m) and within
  // 12 m of the tower sites; `level`: every vertex in the rectangle is dry and within 2 mm of z.
  struct Pad {
    double x = 0, y = 0, yaw = 0, halfX = 0, halfY = 0, apron = 3.5;
    bool bank = false;
    int group = -1;
    double z = 0;        // resolved by pads()
    bool level = false;  // resolved by pads()
    double error = 0;    // resolved: largest |height - z| of a vertex in the rectangle (m)
  };
  // A paved road segment (centre line from a to b, half width): boulders keep clear of it.
  struct Strip { double ax, ay, bx, by, halfWidth; };
  // Level pads and roads, configured like the options above (before first use; a different
  // set afterwards throws std::logic_error). None: the terrain is unchanged.
  static void setSites(const std::vector<Pad>& pads, const std::vector<Strip>& roads);
  static const std::vector<Pad>& pads();  // with z and level resolved (freezes the options)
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
