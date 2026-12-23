// Fruit Fly Town fluid lab: Position Based Fluids in the fountain basin, shown live in Polyscope.
//
//   fft_fluid [scenes/fountain.json]
//
// The scene file gives the time settings, the fluid material, the basin model
// (scripts/assets/basin/basin.json), a block of still water, the fountain jet and optional
// rigid spheres coupled two-way with the water (free, or kinematic: moved along a path).
#include "camera_video.hpp"
#include "fft/io/FluidSceneIO.hpp"
#include "fft/model/FluidSimulation.hpp"
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include "step_settings.hpp"
#include <imgui.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using fft::Vec3;

namespace {
const fs::path root = FFT_SOURCE_DIR;
const double kZero = 0, kOne = 1;  // slider limits
const double kSmallestH = .04, kLargestH = .15;  // particle size slider, m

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

// Each sphere as a single point with the sphere's radius (kinematic ones darker).
void drawBodies(const std::vector<fft::Body>& bodies) {
  for (const auto& b : bodies) {
    Eigen::MatrixXd centre = b.position.transpose();
    auto* cloud = polyscope::registerPointCloud("body " + b.id, centre);
    cloud->setPointRadius(b.radius, false);
    cloud->setPointColor(b.fixed ? glm::vec3{.55f, .3f, .15f} : glm::vec3{.95f, .55f, .2f});
  }
}

// ---------- application

struct FluidApp {
  fs::path scenePath;
  fft::FluidScene scene;
  std::unique_ptr<fft::FluidSimulation> sim;  // water, fountain and bodies
  fft::FluidSolver* solver = nullptr;         // = sim->solver

  // Playback: frame k shows the physics step nearest to k / fps (steps are never shortened).
  int frame = 0;
  bool playing = false;
  double framesDue = 0;
  bool behindRealTime = false;
  double msPerStep = 0;

  int colorBy = 0;  // 0 = speed, 1 = density error
  bool showWalls = false;
  bool showBodyParticles = false;
  bool useGpu = fft::FluidSolver::gpuAvailable();  // CUDA build with an NVIDIA GPU
  double particleSize = 0;  // smoothing radius h in m chosen with the slider; 0 = the scene's
  fft_view::StepSettings steps;  // timestep, PBF iterations, viscosity (overrides of the file's)
  double fileTimestep = 0;       // the scene file's values, for the panel
  fft::FluidMaterial fileMaterial;
  fft_view::CameraVideo video;
  fft_view::EscapedWater escaped;  // ground friction (live) and the optional removal of far water
  fft_view::Cohesion cohesion;     // the pull on thin water (live)
  std::string status;

  void reset() {
    scene = fft::loadFluidScene(scenePath.string());
    fileTimestep = scene.timestep, fileMaterial = scene.material;
    steps.apply(scene);
    // Particle size: the water block, basin and fountain stay the same, so the particle
    // count grows as 1/h^3 (spacing h/2). epsilon scales as 1/h^2 like the scaling scenes
    // (the lambda denominator shrinks as h^2).
    double sceneH = scene.material.smoothing_radius;
    if (particleSize <= 0) particleSize = sceneH;
    scene.material.smoothing_radius = particleSize;
    scene.tuning.relaxation *= (sceneH / particleSize) * (sceneH / particleSize);
    auto device = useGpu ? fft::FluidSolver::Device::Gpu : fft::FluidSolver::Device::Cpu;
    sim = std::make_unique<fft::FluidSimulation>(scene, device);
    solver = sim->solver.get();
    escaped.apply(*solver);
    cohesion.apply(*solver);
    frame = 0;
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
    drawRigid();
    fft_view::fixSceneExtents();  // far-flung particles must not resize the view
  }

  // Bodies and (optionally) their particles at the current state.
  void drawRigid() {
    drawBodies(sim->rigid.bodies);
    if (solver->bodyCount() == 0) return;
    auto* cloud = polyscope::registerPointCloud("body particles", toMatrix(solver->bodyParticles()));
    cloud->setPointRadius(solver->particleSpacing() / 2, false);
    cloud->setPointColor({.3f, .3f, .3f});
    cloud->setEnabled(showBodyParticles);
  }

  // Draws the particles in the simulation; water waiting in the drain is not shown. Liquid particles
  // have the size of the particle spacing. Spray parcels (droplets of millimetres) are small white
  // points, as in fft_app.
  void drawWater() {
    std::vector<Vec3> points, spray;
    std::vector<double> value;
    for (size_t i = 0; i < solver->size(); ++i) {
      if (solver->isSpray(i)) spray.push_back(solver->positions()[i]);
      if (!solver->isActive(i)) continue;
      points.push_back(solver->positions()[i]);
      value.push_back(colorBy == 0 ? solver->velocities()[i].norm()
                                   : solver->densities()[i] / scene.material.rest_density - 1);
    }
    auto* water = polyscope::registerPointCloud("water", toMatrix(points));  // replaces the old one
    water->setPointRadius(solver->particleSpacing() / 2, false);
    auto* q = water->addScalarQuantity(colorBy == 0 ? "speed (m/s)" : "density error", value);
    q->setColorMap(colorBy == 0 ? "blues" : "coolwarm");
    // Fixed ranges, so the colours mean the same in every frame (as in fft_app): still water mid blue,
    // dark blue 4 m/s or more; density: blue 5% too thin, red 5% too dense.
    q->setMapRange(colorBy == 0 ? std::pair<double, double>{-2, 4} : std::pair<double, double>{-.05, .05});
    q->setEnabled(true);
    auto* drops = polyscope::registerPointCloud("spray", toMatrix(spray));
    drops->setPointRadius(solver->particleSpacing() / 8, false);
    drops->setPointColor({.92f, .95f, 1});
  }

  // Next display frame: whole physics steps up to the step nearest to its time.
  void advanceFrame() {
    ++frame;
    long before = sim->stepCount();
    auto start = std::chrono::steady_clock::now();
    sim->advanceTo(double(frame) / scene.fps);
    long taken = sim->stepCount() - before;
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (taken > 0) msPerStep = ms / taken;
    drawWater();
    drawRigid();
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
    size_t active = 0;
    for (size_t i = 0; i < solver->size(); ++i) {
      if (!solver->isActive(i)) continue;
      ++active;
      double error = rho[i] / scene.material.rest_density - 1;
      sum += error;
      worst = std::max(worst, std::abs(error));
      fastest = std::max(fastest, solver->velocities()[i].norm());
    }
    double n = std::max<size_t>(active, 1);
    ImGui::Text("Water particles: %zu (%zu in the pool and jet, %zu in the drain)", solver->size(), active,
                solver->drainedCount());
    ImGui::Text("Wall particles: %zu", solver->boundaryParticles().size());
    ImGui::Text("Time %.2f s   step %ld   dt %.5f s", sim->time(), sim->stepCount(), scene.timestep);
    ImGui::Text("%.2f ms per step on the %s", msPerStep, useGpu ? "GPU (CUDA)" : "CPU (OpenMP)");
    ImGui::Text("Density error: mean %+.2f%%   worst %.1f%%", 100 * sum / n, 100 * worst);
    ImGui::Text("Fastest particle: %.2f m/s", fastest);
    const auto& bodies = sim->rigid.bodies;
    if (bodies.empty()) return;

    // Bodies: height, speed and the water's force compared with the body's weight and with
    // the buoyancy rho g V it would feel fully under water.
    Vec3 momentum = Vec3::Zero();
    for (size_t i = 0; i < solver->size(); ++i)
      if (solver->isActive(i)) momentum += solver->particleMass() * solver->velocities()[i];
    for (size_t b = 0; b < bodies.size(); ++b) {
      const fft::Body& body = bodies[b];
      double g = -scene.gravity.z(), volume = 4.0 / 3 * M_PI * std::pow(body.radius, 3);
      ImGui::Text("%s%s: z %.3f m, speed %.2f m/s", body.id.c_str(), body.fixed ? " (kinematic)" : "",
                  body.position.z(), body.velocity.norm());
      ImGui::Text("   water force up %.1f N (weight %.1f N, rho g V %.1f N)", solver->bodyForce(b).z(), body.mass * g,
                  scene.material.rest_density * g * volume);
      if (!body.fixed) momentum += body.mass * body.velocity;
    }
    ImGui::Text("Momentum of water and free bodies: (%.2f, %.2f, %.2f) kg m/s", momentum.x(), momentum.y(), momentum.z());
  }

  // The camera's and recorder's view of the lab: simulated time, one frame = 1 / fps, the spheres.
  fft_view::LiveSource videoSource() {
    fft_view::LiveSource s;
    s.now = [this] { return sim->time(); };
    s.rate = scene.fps;
    s.advance = [this] { advanceFrame(); };
    s.list = [this] {
      std::vector<const fft::Body*> bodies;
      for (const auto& b : sim->rigid.bodies) bodies.push_back(&b);
      return bodies;
    };
    return s;
  }

  void ui() {
    ImGui::PushItemWidth(180);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
      fft_view::LiveSource source = videoSource();
      bool recording = video.tick(source);  // places the camera; while recording: captures and simulates one frame
      if (recording) playing = false;
      if (!recording && ImGui::Button("Reload scene")) reset();

      ImGui::SeparatorText("Playback");
      if (recording) {
        ImGui::TextColored({1, .6f, .2f, 1}, "Recording: playback and restarts wait until it ends");
      } else {
        if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
        ImGui::SameLine();
        if (ImGui::Button("Step")) advanceFrame();
        ImGui::SameLine();
        if (ImGui::Button("Reset")) reset();
        if (playing) playRealTime();
        if (playing && behindRealTime) ImGui::TextColored({1, .6f, .2f, 1}, "Slower than real time: playing in slow motion");
      }
      ImGui::Checkbox("Fountain on", &sim->fountain->enabled());
      if (!recording) {
        ImGui::BeginDisabled(!fft::FluidSolver::gpuAvailable());
        if (ImGui::Checkbox("Run on the GPU (restarts the scene)", &useGpu)) reset();
        ImGui::EndDisabled();
        if (!fft::FluidSolver::gpuAvailable()) ImGui::TextDisabled("No GPU: built without CUDA or no NVIDIA GPU found");
        ImGui::SliderScalar("particle size h (m)", ImGuiDataType_Double, &particleSize, &kSmallestH, &kLargestH, "%.3f");
        if (ImGui::IsItemDeactivatedAfterEdit()) reset();
        ImGui::TextDisabled("Restarts the scene with the same water: smaller h, more particles (x8 per half)");
      }

      if (ImGui::CollapsingHeader("Timestep (restarts the scene)")) {
        if (recording) ImGui::TextDisabled("(not while recording)");
        else if (steps.ui(fileTimestep, &fileMaterial, scene.fps)) reset();
      }
      if (ImGui::CollapsingHeader("Camera and video")) video.livePanel(source, root / "runs");

      ImGui::SeparatorText("View");
      if (ImGui::RadioButton("Colour by speed", colorBy == 0)) colorBy = 0, drawWater();
      ImGui::SameLine();
      if (ImGui::RadioButton("by density error", colorBy == 1)) colorBy = 1, drawWater();
      if (ImGui::Checkbox("Show wall particles", &showWalls)) polyscope::getPointCloud("wall particles")->setEnabled(showWalls);
      if (solver->bodyCount() > 0 && ImGui::Checkbox("Show body particles", &showBodyParticles))
        polyscope::getPointCloud("body particles")->setEnabled(showBodyParticles);

      ImGui::SeparatorText("PBF tuning (live)");
      auto& t = solver->tuning;
      ImGui::DragScalar("epsilon (relaxation)", ImGuiDataType_Double, &t.relaxation, 10);
      ImGui::DragScalar("k (artificial pressure)", ImGuiDataType_Double, &t.tensileStrength, 1e-5f, nullptr, nullptr, "%.5f");
      ImGui::DragScalar("delta q (x h)", ImGuiDataType_Double, &t.tensileDistance, .01f, nullptr, nullptr, "%.2f");
      ImGui::SliderInt("n", &t.tensileExponent, 1, 8);
      if (solver->bodyCount() > 0)
        ImGui::SliderScalar("body coupling", ImGuiDataType_Double, &t.bodyCoupling, &kZero, &kOne, "%.2f");
      cohesion.ui(*solver, scene.timestep);
      ImGui::SeparatorText("Water outside the basin");
      escaped.ui(*solver);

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
    app.video.cameraFile = root / "runs" / "cameras" / "fft_fluid.json";
    app.video.loadCamera();
    std::snprintf(app.video.recorder.name, sizeof app.video.recorder.name, "fluid");
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
