#include "fft/io/WaterFrames.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
namespace fft {
namespace {
const char kMagic1[8] = {'F', 'F', 'T', 'W', 'A', 'T', 'R', '1'};
const char kMagic2[8] = {'F', 'F', 'T', 'W', 'A', 'T', 'R', '2'};
constexpr size_t kLiquidBytes = 14;  // per liquid particle: 3 float32, speed, density error
constexpr size_t kParcelBytes = 22;  // per parcel: 3 float32, diameter, droplets (float32), speed, kind

template <class T>
void put(std::ofstream& out, const std::vector<T>& values) {
  out.write(reinterpret_cast<const char*>(values.data()), std::streamsize(values.size() * sizeof(T)));
}
template <class T>
void get(std::ifstream& in, std::vector<T>& values, size_t count) {
  values.resize(count);
  in.read(reinterpret_cast<char*>(values.data()), std::streamsize(count * sizeof(T)));
}
}  // namespace

WaterFrame captureWater(const FluidSolver& solver) {
  WaterFrame f;
  const double rest = solver.materialUsed().rest_density;
  for (size_t i = 0; i < solver.size(); ++i) {
    const Vec3& p = solver.positions()[i];
    double speed = solver.velocities()[i].norm();
    if (solver.isSpray(i)) {
      double d = solver.diameters()[i];
      f.parcelXyz.insert(f.parcelXyz.end(), {float(p.x()), float(p.y()), float(p.z())});
      f.parcelDiameter.push_back(float(d));
      f.parcelDroplets.push_back(float(solver.masses()[i] / (rest * M_PI / 6 * d * d * d)));
      f.parcelSpeed.push_back(uint8_t(std::lround(std::clamp(speed, 0.0, 25.5) * 10)));
      f.parcelKind.push_back(solver.isMist(i) ? WaterFrame::kMist : WaterFrame::kDroplets);
      continue;
    }
    if (!solver.isActive(i)) continue;
    f.xyz.insert(f.xyz.end(), {float(p.x()), float(p.y()), float(p.z())});
    f.speed.push_back(uint8_t(std::lround(std::clamp(speed, 0.0, 8.0) * 255 / 8)));
    f.densityError.push_back(int8_t(std::lround(std::clamp(solver.densities()[i] / rest - 1, -.127, .127) * 1000)));
  }
  return f;
}

WaterFrameWriter::WaterFrameWriter(const std::string& path) : out(path, std::ios::binary | std::ios::trunc) {
  if (!out) throw std::runtime_error("Cannot write " + path);
  out.write(kMagic2, sizeof kMagic2);
}

void WaterFrameWriter::append(const WaterFrame& f) {
  uint32_t n = uint32_t(f.size()), k = uint32_t(f.parcels());
  out.write(reinterpret_cast<const char*>(&n), sizeof n);
  put(out, f.xyz), put(out, f.speed), put(out, f.densityError);
  out.write(reinterpret_cast<const char*>(&k), sizeof k);
  put(out, f.parcelXyz), put(out, f.parcelDiameter), put(out, f.parcelDroplets), put(out, f.parcelSpeed), put(out, f.parcelKind);
}

WaterFrameReader::WaterFrameReader(const std::string& path) : in(path, std::ios::binary) {
  char magic[8];
  if (!in || !in.read(magic, sizeof magic)) throw std::runtime_error("Not a water frame file: " + path);
  if (std::memcmp(magic, kMagic2, sizeof magic) == 0) version = 2;
  else if (std::memcmp(magic, kMagic1, sizeof magic) != 0) throw std::runtime_error("Not a water frame file: " + path);
  in.seekg(0, std::ios::end);
  const std::streamoff size = in.tellg();
  std::streamoff at = sizeof magic;
  while (at + 4 <= size) {  // a frame cut off at the end (still being written) is not counted
    uint32_t n, k = 0;
    in.seekg(at);
    in.read(reinterpret_cast<char*>(&n), sizeof n);
    std::streamoff end = at + 4 + std::streamoff(n) * std::streamoff(kLiquidBytes);
    if (version == 2) {
      if (end + 4 > size) break;
      in.seekg(end);
      in.read(reinterpret_cast<char*>(&k), sizeof k);
      end += 4 + std::streamoff(k) * std::streamoff(kParcelBytes);
    }
    if (end > size) break;
    offsets.push_back(at);
    at = end;
  }
  in.clear();
}

WaterFrame WaterFrameReader::read(size_t index) {
  WaterFrame f;
  in.clear();
  in.seekg(offsets.at(index));
  uint32_t n, k = 0;
  in.read(reinterpret_cast<char*>(&n), sizeof n);
  get(in, f.xyz, 3 * size_t(n)), get(in, f.speed, n), get(in, f.densityError, n);
  if (version < 2) return f;
  in.read(reinterpret_cast<char*>(&k), sizeof k);
  get(in, f.parcelXyz, 3 * size_t(k)), get(in, f.parcelDiameter, k), get(in, f.parcelDroplets, k);
  get(in, f.parcelSpeed, k), get(in, f.parcelKind, k);
  return f;
}
}
