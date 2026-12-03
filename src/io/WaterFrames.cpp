#include "fft/io/WaterFrames.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
namespace fft {
namespace {
const char kMagic[8] = {'F', 'F', 'T', 'W', 'A', 'T', 'R', '1'};
}

WaterFrame captureWater(const FluidSolver& solver) {
  WaterFrame f;
  const double rest = solver.materialUsed().rest_density;
  for (size_t i = 0; i < solver.size(); ++i) {
    if (!solver.isActive(i)) continue;
    const Vec3& p = solver.positions()[i];
    f.xyz.insert(f.xyz.end(), {float(p.x()), float(p.y()), float(p.z())});
    f.speed.push_back(uint8_t(std::lround(std::clamp(solver.velocities()[i].norm(), 0.0, 8.0) * 255 / 8)));
    f.densityError.push_back(int8_t(std::lround(std::clamp(solver.densities()[i] / rest - 1, -.127, .127) * 1000)));
  }
  return f;
}

WaterFrameWriter::WaterFrameWriter(const std::string& path) : out(path, std::ios::binary | std::ios::trunc) {
  if (!out) throw std::runtime_error("Cannot write " + path);
  out.write(kMagic, sizeof kMagic);
}

void WaterFrameWriter::append(const WaterFrame& f) {
  uint32_t n = uint32_t(f.size());
  out.write(reinterpret_cast<const char*>(&n), sizeof n);
  out.write(reinterpret_cast<const char*>(f.xyz.data()), std::streamsize(f.xyz.size() * sizeof(float)));
  out.write(reinterpret_cast<const char*>(f.speed.data()), n);
  out.write(reinterpret_cast<const char*>(f.densityError.data()), n);
}

WaterFrameReader::WaterFrameReader(const std::string& path) : in(path, std::ios::binary) {
  char magic[8];
  if (!in || !in.read(magic, sizeof magic) || std::memcmp(magic, kMagic, sizeof magic) != 0)
    throw std::runtime_error("Not a water frame file: " + path);
  for (;;) {
    std::streamoff at = in.tellg();
    uint32_t n;
    if (!in.read(reinterpret_cast<char*>(&n), sizeof n)) break;
    std::streamoff next = at + std::streamoff(sizeof n) + std::streamoff(n) * 14;
    in.seekg(next);
    if (!in) break;  // a frame cut off at the end (still being written): not counted
    offsets.push_back(at);
  }
  in.clear();
}

WaterFrame WaterFrameReader::read(size_t index) {
  WaterFrame f;
  in.clear();
  in.seekg(offsets.at(index));
  uint32_t n;
  in.read(reinterpret_cast<char*>(&n), sizeof n);
  f.xyz.resize(3 * size_t(n));
  f.speed.resize(n);
  f.densityError.resize(n);
  in.read(reinterpret_cast<char*>(f.xyz.data()), std::streamsize(f.xyz.size() * sizeof(float)));
  in.read(reinterpret_cast<char*>(f.speed.data()), n);
  in.read(reinterpret_cast<char*>(f.densityError.data()), n);
  return f;
}
}
