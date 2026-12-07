#include "fft/io/FluidRun.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#ifdef _OPENMP
#include <omp.h>
#endif
namespace fft {
namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {
constexpr uint32_t kVersion = 1;

json toJson(const Vec3& v) { return {v.x(), v.y(), v.z()}; }
Vec3 toVec3(const json& j) { return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()}; }

// Forces a written file onto the disk (see writeText in SceneIO.cpp: WSL shutdowns).
void syncFile(const fs::path& path) {
  int fd = ::open(path.c_str(), O_RDONLY);
  if (fd >= 0) {
    ::fsync(fd);
    ::close(fd);
  }
}

void writeJson(const fs::path& path, const json& j, int indent = -1) {
  std::ofstream file(path);
  file << j.dump(indent) << "\n";
  file.close();
  if (!file) throw std::runtime_error("Cannot write " + path.string());
  syncFile(path);
}

json readJson(const fs::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read " + path.string());
  return json::parse(file);
}

template <class T>
void put(std::ostream& out, const T& value) {
  out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
template <class T>
void putArray(std::ostream& out, const std::vector<T>& values) {
  out.write(reinterpret_cast<const char*>(values.data()), std::streamsize(values.size() * sizeof(T)));
}
template <class T>
T get(std::istream& in) {
  T value{};
  in.read(reinterpret_cast<char*>(&value), sizeof(T));
  if (!in) throw std::runtime_error("Run file ends too early");
  return value;
}
template <class T>
std::vector<T> getArray(std::istream& in, size_t count) {
  std::vector<T> values(count);
  in.read(reinterpret_cast<char*>(values.data()), std::streamsize(count * sizeof(T)));
  if (!in) throw std::runtime_error("Run file ends too early");
  return values;
}

void checkHeader(std::istream& in, const char* magic, const fs::path& path) {
  char found[4];
  in.read(found, 4);
  if (!in || std::memcmp(found, magic, 4) != 0) throw std::runtime_error("Not a fluid run file: " + path.string());
  if (get<uint32_t>(in) != kVersion) throw std::runtime_error("Unknown file version: " + path.string());
}

json frameJson(const FluidFrame& f) {
  json bodies = json::array();
  for (size_t b = 0; b < f.bodies.size(); ++b) {
    const Body& body = f.bodies[b];
    bodies.push_back({{"id", body.id},
                      {"position", toJson(body.position)},
                      {"rotation", {body.rotation.w(), body.rotation.x(), body.rotation.y(), body.rotation.z()}},
                      {"velocity", toJson(body.velocity)},
                      {"angular_velocity", toJson(body.angular_velocity)},
                      {"water_force", toJson(f.bodyForces[b])}});
  }
  json j = {{"frame", f.frame},
          {"time", f.time},
          {"particles", f.particles.size() / 3},
          {"density_error_mean", f.meanDensityError},
          {"density_error_worst", f.worstDensityError},
          {"ms_per_step", f.msPerStep},
          {"bodies", bodies}};
  if (f.hasSpray) {
    const auto& s = f.spray;
    j["spray"] = {{"liquid_kg", s.liquidMass},       {"droplet_kg", s.dropletMass}, {"mist_kg", s.mistMass},
                  {"drained_kg", s.drainedMass},
                  {"liquid", s.liquid},              {"droplet_parcels", s.droplets}, {"mist_parcels", s.mist},
                  {"free_slots", s.free},            {"reservoir_j", s.reservoir},   {"spray_area_m2", s.sprayArea},
                  {"sauter_diameter_m", s.sauterDiameter}, {"new_parcels", s.newParcels}};
  }
  return j;
}

// particles.bin: "FFTP", version, frame count; per frame: count, count * (x, y, z) float32.
void writeParticles(const std::vector<FluidFrame>& frames, const fs::path& path) {
  std::ofstream out(path, std::ios::binary);
  out.write("FFTP", 4);
  put(out, kVersion);
  put(out, uint32_t(frames.size()));
  for (const auto& f : frames) {
    put(out, uint32_t(f.particles.size() / 3));
    putArray(out, f.particles);
  }
  out.close();
  if (!out) throw std::runtime_error("Cannot write " + path.string());
  syncFile(path);
}

// Small basin runs: many frames at once in parallel.
double writeSurfaces(const std::vector<FluidFrame>& frames, double spacing, const fs::path& path, const Progress& progress) {
  int batch = 8;
#ifdef _OPENMP
  batch = std::max(2 * omp_get_max_threads(), 8);
#endif
  return writeSurfaceFile(path.string(), int(frames.size()), [&](int k) { return frames[k].particles; }, spacing, batch, progress);
}
}  // namespace

// surface.bin: "FFTS", version, frame count, then one uint64 byte offset per frame; at each
// offset: vertex count V, triangle count T (uint32), V * (x, y, z) float32, T * (a, b, c)
// uint32. No normals: renderers smooth-shade from the triangles (a quarter less disk).
double writeSurfaceFile(const std::string& file, int total, const std::function<std::vector<float>(int)>& particles,
                        double spacing, int batch, const Progress& progress) {
  auto start = std::chrono::steady_clock::now();
  fs::path path(file);
  std::ofstream out(path, std::ios::binary);
  out.write("FFTS", 4);
  put(out, kVersion);
  put(out, uint32_t(total));
  std::vector<uint64_t> offsets(total, 0);
  std::streampos table = out.tellp();
  putArray(out, offsets);  // filled in at the end
  batch = std::max(batch, 1);
  for (int first = 0; first < total; first += batch) {
    int n = std::min(batch, total - first);
    std::vector<std::vector<float>> points(n);
    for (int k = 0; k < n; ++k) points[k] = particles(first + k);
    std::vector<SurfaceMesh> meshes(n);
#pragma omp parallel for schedule(dynamic) if (n > 1)
    for (int k = 0; k < n; ++k) meshes[k] = reconstructSurface(points[k], spacing);
    for (int k = 0; k < n; ++k) {
      offsets[first + k] = uint64_t(out.tellp());
      put(out, uint32_t(meshes[k].vertices.size() / 3));
      put(out, uint32_t(meshes[k].triangles.size() / 3));
      putArray(out, meshes[k].vertices);
      putArray(out, meshes[k].triangles);
    }
    if (progress) progress(first + n, total);
  }
  out.seekp(table);
  putArray(out, offsets);
  out.close();
  if (!out) throw std::runtime_error("Cannot write " + path.string());
  syncFile(path);
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

FluidFrame captureFrame(const FluidSimulation& sim, int frame, double msPerStep) {
  const FluidSolver& s = *sim.solver;
  FluidFrame f;
  f.frame = frame;
  f.time = sim.time();
  f.msPerStep = msPerStep;
  double rest = sim.scene.material.rest_density, sum = 0;
  size_t active = 0;
  for (size_t i = 0; i < s.size(); ++i) {
    if (!s.isActive(i)) continue;
    const Vec3& p = s.positions()[i];
    f.particles.insert(f.particles.end(), {float(p.x()), float(p.y()), float(p.z())});
    double error = s.densities()[i] / rest - 1;
    sum += error;
    f.worstDensityError = std::max(f.worstDensityError, std::abs(error));
    ++active;
  }
  f.meanDensityError = active ? sum / active : 0;
  f.bodies = sim.rigid.bodies;
  for (size_t b = 0; b < s.bodyCount(); ++b) f.bodyForces.push_back(s.bodyForce(b));
  if (s.spray.enabled) {
    f.hasSpray = true;
    f.water = captureWater(s);
    f.spray = s.sprayStats();
  }
  return f;
}

FluidRun makeFluidRun(const FluidSimulation& sim, std::vector<FluidFrame> frames, double simulateSeconds) {
  const FluidScene& sc = sim.scene;
  const FluidSolver& s = *sim.solver;
  FluidRun run;
  run.scene = sc.source;
  run.basin = sc.basinSource;
  json solids = json::array(), bodies = json::array();
  for (const auto& box : sc.solids) solids.push_back({{"min", toJson(box.min)}, {"max", toJson(box.max)}});
  for (size_t b = 0; b < sc.bodies.size(); ++b)
    bodies.push_back({{"id", sc.bodies[b].id},
                      {"shape", sc.bodies[b].shape},
                      {"radius", sc.bodies[b].radius},
                      {"mass", sc.bodies[b].mass},
                      {"kinematic", sc.motion[b].enabled}});
  long steps = sim.stepCount();
  run.info = {{"schema_version", 1},
              {"kind", "fluid"},
              {"fps", sc.fps},
              {"timestep", sc.timestep},
              {"gravity", toJson(sc.gravity)},
              {"ground_z", sc.groundZ},
              {"smoothing_radius", sc.material.smoothing_radius},
              {"spacing", s.particleSpacing()},
              {"particle_mass", s.particleMass()},
              {"rest_density", sc.material.rest_density},
              {"iterations", sc.material.iterations},
              {"tuning",
               {{"epsilon", s.tuning.relaxation},
                {"k", s.tuning.tensileStrength},
                {"delta_q", s.tuning.tensileDistance},
                {"n", s.tuning.tensileExponent},
                {"body_coupling", s.tuning.bodyCoupling}}},
              {"particles", s.size()},
              {"wall_particles", s.boundaryParticles().size()},
              {"device", s.device() == FluidSolver::Device::Gpu ? "GPU (CUDA)" : "CPU (OpenMP)"},
              {"solids", solids},
              {"bodies", bodies},
              {"steps", steps},
              {"simulate_seconds", simulateSeconds},
              {"ms_per_step", steps > 0 ? 1000 * simulateSeconds / steps : 0.0}};
  run.frames = std::move(frames);
  return run;
}

void writeFluidRun(FluidRun& run, const std::string& folder, const Progress& progress) {
  fs::path dir(folder);
  fs::create_directories(dir);
  json scene = run.scene;
  scene["basin"] = "basin.json";  // the copy beside it, so the folder is self-contained
  writeJson(dir / "scene.json", scene, 2);
  writeJson(dir / "basin.json", run.basin, 2);
  writeParticles(run.frames, dir / "particles.bin");
  if (!run.frames.empty() && run.frames.front().hasSpray) {
    WaterFrameWriter water((dir / "water.bin").string());
    for (const auto& f : run.frames) water.append(f.water);
    water.flush();
  }
  run.info["surface_seconds"] = writeSurfaces(run.frames, run.info.at("spacing").get<double>(), dir / "surface.bin", progress);
  json info = run.info;
  info["frames"] = json::array();
  for (const auto& f : run.frames) info["frames"].push_back(frameJson(f));
  writeJson(dir / "run.json", info);  // last: a folder with run.json is complete
}

std::string newRunFolder(const std::string& runsDir) {
  std::time_t now = std::time(nullptr);
  std::ostringstream stamp;
  stamp << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");
  // Two runs in the same second get _2, _3, ... so nothing is overwritten.
  fs::path dir = fs::path(runsDir) / stamp.str();
  for (int n = 2; fs::exists(dir); ++n) dir = fs::path(runsDir) / (stamp.str() + "_" + std::to_string(n));
  return dir.string();
}

std::string saveFluidRun(FluidRun& run, const std::string& runsDir, const Progress& progress) {
  std::string dir = newRunFolder(runsDir);
  writeFluidRun(run, dir, progress);
  return dir;
}

FluidRun loadFluidRun(const std::string& folder) {
  fs::path dir(folder);
  FluidRun run;
  run.info = readJson(dir / "run.json");
  run.scene = readJson(dir / "scene.json");
  run.basin = readJson(dir / "basin.json");
  json frames = run.info.at("frames");
  run.info.erase("frames");

  std::ifstream in(dir / "particles.bin", std::ios::binary);
  checkHeader(in, "FFTP", dir / "particles.bin");
  uint32_t count = get<uint32_t>(in);
  if (count != frames.size()) throw std::runtime_error("particles.bin and run.json have different frame counts");

  const json& shapes = run.info.at("bodies");
  for (uint32_t k = 0; k < count; ++k) {
    FluidFrame f;
    const json& j = frames[k];
    f.frame = j.at("frame");
    f.time = j.at("time");
    f.meanDensityError = j.at("density_error_mean");
    f.worstDensityError = j.at("density_error_worst");
    f.msPerStep = j.at("ms_per_step");
    f.particles = getArray<float>(in, 3 * size_t(get<uint32_t>(in)));
    for (size_t b = 0; b < j.at("bodies").size(); ++b) {
      const json& state = j["bodies"][b];
      Body body;
      body.id = state.at("id");
      body.shape = shapes[b].at("shape");
      body.radius = shapes[b].at("radius");
      body.mass = shapes[b].at("mass");
      body.fixed = shapes[b].at("kinematic");
      body.position = toVec3(state.at("position"));
      const json& q = state.at("rotation");
      body.rotation = Eigen::Quaterniond(q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>());
      body.velocity = toVec3(state.at("velocity"));
      body.angular_velocity = toVec3(state.at("angular_velocity"));
      f.bodies.push_back(body);
      f.bodyForces.push_back(toVec3(state.at("water_force")));
    }
    run.frames.push_back(std::move(f));
  }
  return run;
}

SurfaceMesh loadSurfaceFrame(const std::string& folder, int index) {
  fs::path path = fs::path(folder) / "surface.bin";
  std::ifstream in(path, std::ios::binary);
  checkHeader(in, "FFTS", path);
  uint32_t count = get<uint32_t>(in);
  if (index < 0 || uint32_t(index) >= count) throw std::runtime_error("No such frame in surface.bin");
  in.seekg(std::streamoff(12 + 8 * size_t(index)));
  in.seekg(std::streamoff(get<uint64_t>(in)));
  SurfaceMesh mesh;
  uint32_t vertices = get<uint32_t>(in), triangles = get<uint32_t>(in);
  mesh.vertices = getArray<float>(in, 3 * size_t(vertices));
  mesh.triangles = getArray<uint32_t>(in, 3 * size_t(triangles));
  return mesh;
}

std::vector<std::string> listFluidRuns(const std::string& runsDir) {
  std::vector<std::string> names;
  if (!fs::exists(runsDir)) return names;
  for (const auto& entry : fs::directory_iterator(runsDir))
    if (entry.is_directory() && fs::exists(entry.path() / "run.json")) names.push_back(entry.path().filename().string());
  std::sort(names.rbegin(), names.rend());  // timestamps: newest first; "latest" sorts first
  return names;
}
}
