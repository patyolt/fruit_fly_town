// Fruit Fly Town fluid lab: Position Based Fluids in the fountain basin, shown live in Polyscope.
//
//   fft_fluid [scenes/fountain.json]
//
// The scene file gives the time settings, the fluid material, the basin model
// (scripts/assets/basin/basin.json), a block of still water and the fountain jet.
#include "fft/solvers/FluidSolver.hpp"
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numeric>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using fft::Vec3;
using json = nlohmann::json;

namespace {
const fs::path root = FFT_SOURCE_DIR;

// ---------- scene file

struct Fountain {
  bool enabled = true;
  Vec3 nozzle{0, 0, .45};
  Vec3 direction{0, 0, 1};
  double speed = 2.5;     // m/s
  double radius = .08;    // m, radius of the jet
  size_t maxParticles = 4500;
};

struct FluidScene {
  int fps = 30;                 // display frames per second
  double timestep = 1.0 / 240;  // s, every physics step has exactly this length
  Vec3 gravity{0, 0, -9.81};
  double groundZ = 0;
  fft::FluidMaterial material;
  std::vector<fft::SolidBox> solids;  // the basin
  Vec3 waterMin, waterMax;            // block of still water at the start
  Fountain fountain;
};

Vec3 readVec3(const json& j) { return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()}; }

json readJson(const fs::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read " + path.string());
  return json::parse(file);
}

FluidScene loadFluidScene(const fs::path& path) {
  json j = readJson(path);
  FluidScene s;

  json settings = j.value("settings", json::object());
  s.fps = settings.value("fps", s.fps);
  s.timestep = settings.value("timestep", s.timestep);
  if (settings.contains("gravity")) s.gravity = readVec3(settings["gravity"]);
  s.groundZ = settings.value("ground_z", s.groundZ);

  json m = j.value("material", json::object());
  s.material.rest_density = m.value("density", s.material.rest_density);
  s.material.viscosity = m.value("viscosity", s.material.viscosity);
  s.material.smoothing_radius = m.value("smoothing_radius", s.material.smoothing_radius);
  s.material.iterations = m.value("iterations", s.material.iterations);
  if (!s.material.valid()) throw std::runtime_error("Invalid fluid material in " + path.string());

  // The basin model lives in its own asset file; its path is relative to the scene file.
  json basin = readJson(path.parent_path() / j.at("basin").get<std::string>());
  for (const auto& box : basin.at("solids")) s.solids.push_back({readVec3(box.at("min")), readVec3(box.at("max"))});

  s.waterMin = readVec3(j.at("water_block").at("min"));
  s.waterMax = readVec3(j.at("water_block").at("max"));

  json f = j.value("fountain", json::object());
  s.fountain.enabled = f.value("enabled", s.fountain.enabled);
  if (f.contains("nozzle")) s.fountain.nozzle = readVec3(f["nozzle"]);
  if (f.contains("direction")) s.fountain.direction = readVec3(f["direction"]).normalized();
  s.fountain.speed = f.value("speed", s.fountain.speed);
  s.fountain.radius = f.value("radius", s.fountain.radius);
  s.fountain.maxParticles = f.value("max_particles", s.fountain.maxParticles);
  return s;
}

// Fills the box [min, max] with particles on a lattice of the rest spacing, the outer
// particles half a spacing inside the box (so they touch walls at the right distance).
void fillBlock(fft::FluidSolver& solver, const Vec3& min, const Vec3& max) {
  double s = solver.particleSpacing();
  for (double x = min.x() + s / 2; x < max.x(); x += s)
    for (double y = min.y() + s / 2; y < max.y(); y += s)
      for (double z = min.z() + s / 2; z < max.z(); z += s) solver.addParticle({x, y, z});
}

// ---------- fountain jet

// Emits a disc of particles at the nozzle each time the previous disc has moved one spacing,
// so neighbouring discs start exactly at the rest spacing. Once maxParticles exist it acts as
// a pump instead: the lowest particles in the pool are moved back to the nozzle.
class FountainEmitter {
 public:
  FountainEmitter(const Fountain& f, double spacing) : fountain(f), spacing(spacing) {
    Vec3 helper = std::abs(f.direction.z()) < .9 ? Vec3::UnitZ() : Vec3::UnitX();
    Vec3 u = f.direction.cross(helper).normalized();
    Vec3 w = f.direction.cross(u);
    int reach = int(f.radius / spacing);
    for (int a = -reach; a <= reach; ++a)
      for (int b = -reach; b <= reach; ++b) {
        Vec3 offset = spacing * (a * u + b * w);
        if (offset.norm() <= f.radius + 1e-9) disc.push_back(offset);
      }
  }

  void update(fft::FluidSolver& solver, double dt) {
    if (!fountain.enabled) return;
    sinceLastDisc += dt;
    double interval = spacing / fountain.speed;  // time for a disc to move one spacing
    if (sinceLastDisc < interval) return;
    sinceLastDisc -= interval;

    Vec3 velocity = fountain.speed * fountain.direction;
    if (solver.size() + disc.size() <= fountain.maxParticles) {
      for (const Vec3& offset : disc) solver.addParticle(fountain.nozzle + offset, velocity);
      return;
    }
    // Pump: reuse the lowest particles, so the amount of water stays constant.
    std::vector<size_t> order(solver.size());
    std::iota(order.begin(), order.end(), 0);
    const auto& p = solver.positions();
    std::nth_element(order.begin(), order.begin() + disc.size(), order.end(),
                     [&](size_t a, size_t b) { return p[a].z() < p[b].z(); });
    for (size_t k = 0; k < disc.size(); ++k) solver.setParticle(order[k], fountain.nozzle + disc[k], velocity);
  }

  bool& enabled() { return fountain.enabled; }

 private:
  Fountain fountain;
  double spacing;
  std::vector<Vec3> disc;  // particle offsets across the jet
  double sinceLastDisc = 0;
};

// ---------- drawing

Eigen::MatrixXd toMatrix(const std::vector<Vec3>& points) {
  Eigen::MatrixXd m(points.size(), 3);
  for (size_t i = 0; i < points.size(); ++i) m.row(i) = points[i].transpose();
  return m;
}

void drawBasin(const std::vector<fft::SolidBox>& solids) {
  Eigen::MatrixXd v(8 * solids.size(), 3);
  Eigen::MatrixXi f(12 * solids.size(), 3);
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (size_t k = 0; k < solids.size(); ++k) {
    for (int i = 0; i < 8; ++i) {  // corner i: bit 0/1/2 picks min or max in x/y/z
      Vec3 c((i & 1) ? solids[k].max.x() : solids[k].min.x(), (i & 2) ? solids[k].max.y() : solids[k].min.y(),
             (i & 4) ? solids[k].max.z() : solids[k].min.z());
      v.row(8 * k + i) = c.transpose();
    }
    for (int q = 0; q < 6; ++q) {
      int o = int(8 * k);
      f.row(12 * k + 2 * q) << o + quads[q][0], o + quads[q][1], o + quads[q][2];
      f.row(12 * k + 2 * q + 1) << o + quads[q][0], o + quads[q][2], o + quads[q][3];
    }
  }
  auto* mesh = polyscope::registerSurfaceMesh("basin", v, f);
  mesh->setSurfaceColor({.62f, .6f, .56f});
  mesh->setTransparency(.35f);
}

// ---------- application

struct FluidApp {
  fs::path scenePath;
  FluidScene scene;
  std::unique_ptr<fft::FluidSolver> solver;
  std::unique_ptr<FountainEmitter> fountain;

  // Playback: frame k shows the physics step nearest to k / fps (steps are never shortened).
  int frame = 0;
  long steps = 0;
  bool playing = false;
  double framesDue = 0;
  bool behindRealTime = false;
  double msPerStep = 0;

  int colorBy = 0;  // 0 = speed, 1 = density error
  bool showWalls = false;
  std::string status;

  void reset() {
    scene = loadFluidScene(scenePath);
    solver = std::make_unique<fft::FluidSolver>(scene.material);
    solver->setGround(scene.groundZ);
    for (const auto& box : scene.solids) solver->addSolid(box);
    fillBlock(*solver, scene.waterMin, scene.waterMax);
    fountain = std::make_unique<FountainEmitter>(scene.fountain, solver->particleSpacing());
    frame = 0;
    steps = 0;
    playing = false;
    framesDue = 0;

    polyscope::removeAllStructures();
    polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
    polyscope::options::groundPlaneHeight = float(scene.groundZ);
    drawBasin(scene.solids);
    auto* walls = polyscope::registerPointCloud("wall particles", toMatrix(solver->boundaryParticles()));
    walls->setPointRadius(solver->particleSpacing() / 2, false);
    walls->setPointColor({.4f, .4f, .4f});
    walls->setEnabled(showWalls);
    drawWater();
  }

  void drawWater() {
    auto* water = polyscope::registerPointCloud("water", toMatrix(solver->positions()));  // replaces the old one
    water->setPointRadius(solver->particleSpacing() / 2, false);
    std::vector<double> value(solver->size());
    for (size_t i = 0; i < solver->size(); ++i)
      value[i] = colorBy == 0 ? solver->velocities()[i].norm()
                              : solver->densities()[i] / scene.material.rest_density - 1;
    auto* q = water->addScalarQuantity(colorBy == 0 ? "speed (m/s)" : "density error", value);
    q->setColorMap(colorBy == 0 ? "blues" : "coolwarm");
    if (colorBy == 1) q->setMapRange({-.05, .05});
    q->setEnabled(true);
  }

  // Next display frame: whole physics steps up to the step nearest to its time.
  void advanceFrame() {
    ++frame;
    long target = std::lround(double(frame) / scene.fps / scene.timestep);
    auto start = std::chrono::steady_clock::now();
    long taken = 0;
    for (; steps < target; ++steps, ++taken) {
      fountain->update(*solver, scene.timestep);
      solver->step(scene.timestep, scene.gravity);
    }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (taken > 0) msPerStep = ms / taken;
    drawWater();
  }

  // Same real-time pacing as fft_app: slow motion instead of skipping when behind.
  void playRealTime() {
    framesDue += ImGui::GetIO().DeltaTime * scene.fps;
    if (framesDue >= 1) {
      advanceFrame();
      framesDue -= 1;
    }
    behindRealTime = framesDue >= 1;
    if (behindRealTime) framesDue = 0;
  }

  void statistics() {
    const auto& rho = solver->densities();
    double sum = 0, worst = 0, fastest = 0;
    for (size_t i = 0; i < solver->size(); ++i) {
      double error = rho[i] / scene.material.rest_density - 1;
      sum += error;
      worst = std::max(worst, std::abs(error));
      fastest = std::max(fastest, solver->velocities()[i].norm());
    }
    double n = std::max<size_t>(solver->size(), 1);
    ImGui::Text("Water particles: %zu   wall particles: %zu", solver->size(), solver->boundaryParticles().size());
    ImGui::Text("Time %.2f s   step %ld   dt %.5f s   %.1f ms/step", steps * scene.timestep, steps, scene.timestep, msPerStep);
    ImGui::Text("Density error: mean %+.2f%%   worst %.1f%%", 100 * sum / n, 100 * worst);
    ImGui::Text("Fastest particle: %.2f m/s", fastest);
  }

  void ui() {
    ImGui::PushItemWidth(180);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
      if (ImGui::Button("Reload scene")) reset();

      ImGui::SeparatorText("Playback");
      if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
      ImGui::SameLine();
      if (ImGui::Button("Step")) advanceFrame();
      ImGui::SameLine();
      if (ImGui::Button("Reset")) reset();
      if (playing) playRealTime();
      if (playing && behindRealTime) ImGui::TextColored({1, .6f, .2f, 1}, "Slower than real time: playing in slow motion");
      ImGui::Checkbox("Fountain on", &fountain->enabled());

      ImGui::SeparatorText("View");
      if (ImGui::RadioButton("Colour by speed", colorBy == 0)) colorBy = 0, drawWater();
      ImGui::SameLine();
      if (ImGui::RadioButton("by density error", colorBy == 1)) colorBy = 1, drawWater();
      if (ImGui::Checkbox("Show wall particles", &showWalls)) polyscope::getPointCloud("wall particles")->setEnabled(showWalls);

      ImGui::SeparatorText("PBF tuning (live)");
      auto& t = solver->tuning;
      ImGui::DragScalar("epsilon (relaxation)", ImGuiDataType_Double, &t.relaxation, 10);
      ImGui::DragScalar("k (artificial pressure)", ImGuiDataType_Double, &t.tensileStrength, 1e-5f, nullptr, nullptr, "%.5f");
      ImGui::DragScalar("delta q (x h)", ImGuiDataType_Double, &t.tensileDistance, .01f, nullptr, nullptr, "%.2f");
      ImGui::SliderInt("n", &t.tensileExponent, 1, 8);

      ImGui::SeparatorText("Statistics");
      statistics();
    } catch (const std::exception& e) {
      status = e.what();
      playing = false;
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) {
    std::cerr << "Usage: fft_fluid [scene.json]\n";
    return 2;
  }
  FluidApp app;
  app.scenePath = fs::absolute(argc == 2 ? fs::path(argv[1]) : root / "scenes" / "fountain.json");
  try {
    polyscope::options::programName = "Fruit Fly Town: fluid lab";
    polyscope::view::upDir = polyscope::UpDir::ZUp;
#if defined(__linux__)
    if (std::getenv("WSL_DISTRO_NAME")) {  // WSLg: NVIDIA via Mesa D3D12, X11 (Wayland path crashes here)
      setenv("GALLIUM_DRIVER", "d3d12", 0);
      setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA", 0);
      glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
    }
#endif
    polyscope::init();
    app.reset();
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
