#pragma once
#include "fft/solvers/FluidSolver.hpp"
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>
namespace fft {

// The water of a run, one record per output frame, in water.bin (docs/INTERFACES.md, FFTWATR2;
// FFTWATR1 files are still read): the liquid particles (not those waiting in the drain), their
// positions (float32 x, y, z), speed (uint8, 0..8 m/s in steps of 8/255) and density error
// rho/rho0 - 1 (int8, -0.127..0.127 in steps of 0.001), about 14 bytes per particle; then the
// spray parcels (FluidSolver::Spray): position, droplet diameter (m) and number of droplets
// (float32), speed (uint8, 0..25.5 m/s in steps of 0.1) and kind (droplets or mist), 22 bytes.
struct WaterFrame {
  static constexpr uint8_t kDroplets = 1, kMist = 2;
  std::vector<float> xyz;
  std::vector<uint8_t> speed;
  std::vector<int8_t> densityError;
  std::vector<float> parcelXyz, parcelDiameter, parcelDroplets;
  std::vector<uint8_t> parcelSpeed, parcelKind;
  size_t size() const { return speed.size(); }      // liquid particles
  size_t parcels() const { return parcelSpeed.size(); }
  float speedOf(size_t i) const { return speed[i] * (8.0f / 255); }
  float densityErrorOf(size_t i) const { return densityError[i] * .001f; }
};

WaterFrame captureWater(const FluidSolver& solver);

class WaterFrameWriter {
 public:
  explicit WaterFrameWriter(const std::string& path);  // truncates
  void append(const WaterFrame& frame);
  void flush() { out.flush(); }

 private:
  std::ofstream out;
};

class WaterFrameReader {
 public:
  explicit WaterFrameReader(const std::string& path);  // indexes the frames (reads them on demand)
  size_t frames() const { return offsets.size(); }
  WaterFrame read(size_t index);

 private:
  std::ifstream in;
  int version = 1;
  std::vector<std::streamoff> offsets;
};
}
