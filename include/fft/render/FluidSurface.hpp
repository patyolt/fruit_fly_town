#pragma once
#include <cstdint>
#include <vector>
namespace fft {

// A triangle mesh of the water surface: per vertex a position and a unit normal (x, y, z
// each), three vertex indices per triangle, counter-clockwise seen from outside the water.
struct SurfaceMesh {
  std::vector<float> vertices, normals;
  std::vector<uint32_t> triangles;
};

// Turns water particles (x, y, z, x, y, z, ...) into a continuous surface, for rendering only:
//  1. Scalar field on a grid of cell size spacing / 2 (Zhu & Bridson 2005): at each grid
//     point x, phi(x) = |x - xbar| - r, where xbar is the mean of the particles within
//     2 spacings weighted by k(d) = (1 - d^2 / (2 spacing)^2)^3, and r = 0.75 spacing.
//     phi < 0 inside the water. A flat layer of particles gives a flat surface, a lone drop a
//     small sphere, so thin jets and drops stay visible.
//  2. Marching cubes extracts the zero level set (MarchingCubeCpp, public domain).
// The grid is sparse: only blocks of 32^3 cells near particles are filled (in parallel) and
// their meshes are welded along shared block faces, so a lake hundreds of metres wide works.
// Normals are the normalised sums of the adjacent triangle normals (smooth shading).
SurfaceMesh reconstructSurface(const std::vector<float>& particles, double spacing);
}
