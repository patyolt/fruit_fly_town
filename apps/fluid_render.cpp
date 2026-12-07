// Fruit Fly Town fluid renderer: simulate a fluid scene as a run, keep runs on disk, replay
// them in Polyscope and render them in Blender with a reconstructed water surface.
// (fft_fluid stays the interactive testing lab; this app is the run + Blender path.)
//
//   fft_fluid_render                                         window
//   fft_fluid_render scene.json [--seconds S] [--cpu]        no window: simulate, save, summary
//
// Runs go to runs/fluid/<date_time>/ (format: docs/INTERFACES.md). In the window, a finished
// simulation is written to runs/fluid/latest/ until "Save run" (or auto-save) keeps it.
#include "camera_video.hpp"
#include "fft/io/FluidRun.hpp"
#include "step_settings.hpp"
#include "fft/io/FluidSceneIO.hpp"
#include "fft/model/FluidSimulation.hpp"
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using fft::Vec3;
using json = nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace {
const fs::path root = FFT_SOURCE_DIR;
const fs::path fluidRuns = root / "runs" / "fluid";

double millisecondsSince(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// ---------- recording a run (shared by the window and the command line)

// Steps the simulation to the next display frame and records it; returns the step time (ms).
struct Recorder {
  std::unique_ptr<fft::FluidSimulation> sim;
  std::vector<fft::FluidFrame> frames;
  int totalFrames = 0;
  double stepMilliseconds = 0;  // time spent in physics steps only

  Recorder(const fft::FluidScene& scene, fft::FluidSolver::Device device, double seconds) {
    sim = std::make_unique<fft::FluidSimulation>(scene, device);
    totalFrames = int(std::lround(seconds * scene.fps)) + 1;  // frame 1 = start state
    frames.push_back(fft::captureFrame(*sim, 1, 0));
  }
  bool done() const { return int(frames.size()) >= totalFrames; }
  void nextFrame() {
    int frame = int(frames.size()) + 1;
    long before = sim->stepCount();
    auto start = Clock::now();
    sim->advanceTo((frame - 1.0) / sim->scene.fps);
    double ms = millisecondsSince(start);
    stepMilliseconds += ms;
    long steps = sim->stepCount() - before;
    frames.push_back(fft::captureFrame(*sim, frame, steps > 0 ? ms / steps : 0));
  }
  fft::FluidRun finish() { return fft::makeFluidRun(*sim, std::move(frames), stepMilliseconds / 1000); }
};

fft::FluidSolver::Device pickDevice(bool gpu) {
  return gpu && fft::FluidSolver::gpuAvailable() ? fft::FluidSolver::Device::Gpu : fft::FluidSolver::Device::Cpu;
}

uintmax_t folderBytes(const fs::path& dir) {
  uintmax_t total = 0;
  for (const auto& entry : fs::directory_iterator(dir))
    if (entry.is_regular_file()) total += entry.file_size();
  return total;
}

// What a run shows, for the terminal and the window: speed, density error, bodies.
std::string summary(const fft::FluidRun& run, const fs::path& dir) {
  const json& i = run.info;
  double ms = i.at("ms_per_step"), dt = i.at("timestep");
  double meanError = 0, worstError = 0;
  int counted = 0;
  for (const auto& f : run.frames)
    if (f.time >= 1.0) {  // after the first second (the start block settles)
      meanError += f.meanDensityError;
      worstError = std::max(worstError, f.worstDensityError);
      ++counted;
    }
  char line[512];
  std::string text;
  std::snprintf(line, sizeof line, "%zu frames, h = %.3f m, %d water particles (%d wall), %s\n", run.frames.size(),
                i.at("smoothing_radius").get<double>(), i.at("particles").get<int>(), i.at("wall_particles").get<int>(),
                i.at("device").get<std::string>().c_str());
  text += line;
  std::snprintf(line, sizeof line, "%.2f ms per step (%.2fx real time), %ld steps, surfaces %.1f s\n", ms,
                ms > 0 ? dt * 1000 / ms : 0.0, i.at("steps").get<long>(), i.value("surface_seconds", 0.0));
  text += line;
  if (counted > 0) {
    std::snprintf(line, sizeof line, "density error after 1 s: mean %+.2f%%, worst %.1f%%\n", 100 * meanError / counted,
                  100 * worstError);
    text += line;
  }
  for (size_t b = 0; b < i.at("bodies").size(); ++b) {
    double low = 1e9, high = -1e9, speed = 0;
    int late = 0;
    double end = run.frames.back().time;
    for (const auto& f : run.frames)
      if (f.time >= end / 2) {  // second half of the run
        low = std::min(low, f.bodies[b].position.z());
        high = std::max(high, f.bodies[b].position.z());
        speed += f.bodies[b].velocity.norm();
        ++late;
      }
    const fft::Body& last = run.frames.back().bodies[b];
    std::snprintf(line, sizeof line, "%s: end at (%.2f, %.2f, %.3f) m; second half z %.3f..%.3f m, mean speed %.2f m/s\n",
                  last.id.c_str(), last.position.x(), last.position.y(), last.position.z(), low, high,
                  late ? speed / late : 0.0);
    text += line;
  }
  if (!run.frames.empty() && run.frames.back().hasSpray) {  // the spray budget at a few times
    size_t step = std::max<size_t>(1, run.frames.size() / 5);
    for (size_t k = 0; k < run.frames.size(); k += step) {
      const auto& f = run.frames[k];
      const auto& s = f.spray;
      std::snprintf(line, sizeof line, "t %5.2f s: liquid %.2f kg, droplets %.3f kg (%zu), mist %.4f kg (%zu), drained %.2f kg, d32 %.2g m, new parcels %zu, total %.3f kg\n",
                    f.time, s.liquidMass, s.dropletMass, s.droplets, s.mistMass, s.mist, s.drainedMass, s.sauterDiameter,
                    s.newParcels, s.total());
      text += line;
    }
  }
  if (!dir.empty()) {
    std::snprintf(line, sizeof line, "run size %.1f MB: %s\n", folderBytes(dir) / 1e6, dir.c_str());
    text += line;
  }
  return text;
}

// ---------- command line: simulate, save, print

int runWithoutWindow(const fs::path& scenePath, double seconds, bool gpu) {
  fft::FluidScene scene = fft::loadFluidScene(scenePath.string());
  Recorder recorder(scene, pickDevice(gpu), seconds);
  std::printf("Simulating %s for %.1f s (%d frames)\n", scenePath.filename().c_str(), seconds, recorder.totalFrames);
  while (!recorder.done()) {
    recorder.nextFrame();
    if (recorder.frames.size() % scene.fps == 0 || recorder.done())
      std::printf("\r  %.1f / %.1f s simulated", recorder.frames.back().time, seconds), std::fflush(stdout);
  }
  std::printf("\nBuilding the water surface and saving\n");
  fft::FluidRun run = recorder.finish();
  std::string dir = fft::saveFluidRun(run, fluidRuns.string(), [](int done, int total) {
    std::printf("\r  surface %d / %d frames", done, total);
    std::fflush(stdout);
  });
  std::printf("\n%s", summary(run, dir).c_str());
  std::printf("Saved run to %s\n", dir.c_str());
  return 0;
}

// ---------- Blender

std::string quote(const fs::path& p) { return "'" + p.string() + "'"; }

// $BLENDER_BIN, else ~/.local/bin/blender (installed by scripts/install_blender.sh), else PATH.
fs::path blenderBinary() {
  if (const char* env = std::getenv("BLENDER_BIN")) return env;
  if (const char* home = std::getenv("HOME")) {
    fs::path local = fs::path(home) / ".local/bin/blender";
    if (fs::exists(local)) return local;
  }
  return "blender";
}

// Starts Blender on a run folder, in the background so this window stays usable.
void launchBlender(const fs::path& dir, bool background) {
  std::string cmd = "WAYLAND_DISPLAY= " + quote(blenderBinary());  // X11: Wayland crashes under WSLg
  cmd += background ? " --background" : " --gpu-backend opengl";
  cmd += " --factory-startup --python-exit-code 1 --python " + quote(root / "scripts" / "blender_fluid.py");
  cmd += " -- " + quote(dir);
  if (background) cmd += " --render " + quote(dir / "render");
  cmd += " > " + quote(dir / "blender.log") + " 2>&1 &";
  if (std::system(cmd.c_str()) != 0) throw std::runtime_error("Could not start Blender");
}

// ---------- Polyscope drawing

Eigen::MatrixXd pointsMatrix(const std::vector<float>& xyz) {
  Eigen::MatrixXd m(xyz.size() / 3, 3);
  for (size_t i = 0; i < xyz.size() / 3; ++i) m.row(i) << xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2];
  return m;
}

void drawBasin(const json& solids) {
  Eigen::MatrixXd v(8 * solids.size(), 3);
  Eigen::MatrixXi f(12 * solids.size(), 3);
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (size_t k = 0; k < solids.size(); ++k) {
    const json &lo = solids[k].at("min"), &hi = solids[k].at("max");
    for (int i = 0; i < 8; ++i)  // corner i: bit 0/1/2 picks min or max in x/y/z
      v.row(8 * k + i) << (i & 1 ? hi : lo)[0].get<double>(), (i & 2 ? hi : lo)[1].get<double>(),
          (i & 4 ? hi : lo)[2].get<double>();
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

void drawBodies(const std::vector<fft::Body>& bodies) {
  for (const auto& b : bodies) {
    Eigen::MatrixXd centre = b.position.transpose();
    auto* cloud = polyscope::registerPointCloud("body " + b.id, centre);
    cloud->setPointRadius(b.radius, false);
    cloud->setPointColor(b.fixed ? glm::vec3{.55f, .3f, .15f} : glm::vec3{.95f, .55f, .2f});
  }
}

void drawParticles(const std::vector<float>& xyz, double spacing, bool enabled) {
  auto* water = polyscope::registerPointCloud("water particles", pointsMatrix(xyz));
  water->setPointRadius(spacing / 2, false);
  water->setPointColor({.2f, .45f, .85f});
  water->setEnabled(enabled);
}

void drawSurface(const fft::SurfaceMesh& mesh, bool enabled) {
  if (mesh.triangles.empty()) {
    if (polyscope::hasSurfaceMesh("water surface")) polyscope::removeSurfaceMesh("water surface");
    return;
  }
  Eigen::MatrixXi f(mesh.triangles.size() / 3, 3);
  for (size_t t = 0; t < mesh.triangles.size() / 3; ++t)
    f.row(t) << int(mesh.triangles[3 * t]), int(mesh.triangles[3 * t + 1]), int(mesh.triangles[3 * t + 2]);
  auto* surface = polyscope::registerSurfaceMesh("water surface", pointsMatrix(mesh.vertices), f);
  surface->setSurfaceColor({.25f, .55f, .9f});
  surface->setSmoothShade(true);
  surface->setTransparency(.7f);
  surface->setEnabled(enabled);
}

// ---------- the window

struct App {
  // Scene and simulation
  std::vector<fs::path> scenes;  // scenes/*.json that are fluid scenes (have a "basin")
  int sceneIndex = 0;
  float seconds = 10;
  fft_view::StepSettings steps;  // timestep, PBF iterations, viscosity (overrides of the scene file's)
  std::pair<fs::path, fft::FluidScene> fileScene;  // the selected scene file's values, for the panel
  bool useGpu = fft::FluidSolver::gpuAvailable();
  bool previewSurface = false;  // reconstruct the surface of the frame shown while simulating
  std::unique_ptr<Recorder> recorder;
  Clock::time_point simulationStart;

  // Writing a finished run happens on its own thread (the surfaces take a while).
  std::thread writer;
  std::atomic<int> writtenFrames{0}, framesToWrite{0};
  std::atomic<bool> writing{false};
  std::mutex resultMutex;
  std::string writtenDir, writtenSummary, writeError;

  // Runs on disk
  bool autoSave = false;
  bool latestSaved = false;
  std::string selectedRun;
  bool blenderBackground = false;

  // Replay
  std::unique_ptr<fft::FluidRun> replay;
  fs::path replayDir;
  int replayFrame = 0;
  bool replayPlaying = false;
  double framesDue = 0;
  bool showParticles = false, showSurface = true;

  std::string status;

  ~App() {
    if (writer.joinable()) writer.join();
  }

  void findScenes() {
    for (const auto& entry : fs::directory_iterator(root / "scenes")) {
      if (entry.path().extension() != ".json") continue;
      try {
        std::ifstream file(entry.path());
        if (json::parse(file).contains("basin")) scenes.push_back(entry.path());
      } catch (const std::exception&) {
      }
    }
    std::sort(scenes.begin(), scenes.end());
  }

  // ----- simulating

  void startSimulation() {
    fft::FluidScene scene = fft::loadFluidScene(scenes.at(sceneIndex).string());
    steps.apply(scene);  // also written into the run's scene.json
    replay.reset();
    polyscope::removeAllStructures();
    recorder = std::make_unique<Recorder>(scene, pickDevice(useGpu), seconds);
    simulationStart = Clock::now();
    json solids = json::array();
    for (const auto& box : scene.solids)
      solids.push_back({{"min", {box.min.x(), box.min.y(), box.min.z()}}, {"max", {box.max.x(), box.max.y(), box.max.z()}}});
    drawBasin(solids);
    fft_view::fixSceneExtents();  // from the basin: far-flung particles must not resize the view
    status = "Simulating " + scenes[sceneIndex].filename().string();
  }

  // Simulates frames for about 30 ms per window frame, then shows the newest one.
  void continueSimulation() {
    auto start = Clock::now();
    while (!recorder->done() && millisecondsSince(start) < 30) recorder->nextFrame();
    const fft::FluidFrame& f = recorder->frames.back();
    double spacing = recorder->sim->solver->particleSpacing();
    drawParticles(f.particles, spacing, !previewSurface);
    if (previewSurface) drawSurface(fft::reconstructSurface(f.particles, spacing), true);
    drawBodies(f.bodies);
    if (recorder->done()) finishSimulation();
  }

  // Hands the frames to the writer thread: runs/fluid/latest, or a new run with auto-save.
  void finishSimulation() {
    auto run = std::make_shared<fft::FluidRun>(recorder->finish());
    recorder.reset();
    if (writer.joinable()) writer.join();
    writing = true;
    writtenFrames = 0;
    framesToWrite = int(run->frames.size());
    bool save = autoSave;
    status = "Building the water surface";
    writer = std::thread([this, run, save] {
      try {
        auto progress = [this](int done, int) { writtenFrames = done; };
        std::string dir = (fluidRuns / "latest").string();
        if (save) dir = fft::saveFluidRun(*run, fluidRuns.string(), progress);
        else {
          fs::remove_all(dir);
          fft::writeFluidRun(*run, dir, progress);
        }
        std::lock_guard lock(resultMutex);
        writtenDir = dir;
        writtenSummary = summary(*run, dir);
      } catch (const std::exception& e) {
        std::lock_guard lock(resultMutex);
        writeError = e.what();
      }
      writing = false;
    });
    latestSaved = save;
  }

  // When the writer is done: report, and open the run for replay.
  void checkWriter() {
    if (writing || !writer.joinable()) return;
    writer.join();
    std::lock_guard lock(resultMutex);
    if (!writeError.empty()) {
      status = "Writing the run failed: " + writeError;
      writeError.clear();
      return;
    }
    selectedRun = fs::path(writtenDir).filename().string();
    status = (latestSaved ? "Saved run to " : "Simulated into runs/fluid/latest (not saved): ") + writtenDir + "\n" +
             writtenSummary;
    openReplay(writtenDir);
  }

  // Keeps runs/fluid/latest: copies it to a new dated run folder.
  void saveLatest() {
    fs::path dir = fft::newRunFolder(fluidRuns.string());
    fs::copy(fluidRuns / "latest", dir, fs::copy_options::recursive);
    latestSaved = true;
    selectedRun = dir.filename().string();
    replayDir = dir;
    status = "Saved run to " + dir.string();
  }

  // ----- replay

  void openReplay(const fs::path& dir) {
    replay = std::make_unique<fft::FluidRun>(fft::loadFluidRun(dir.string()));
    replayDir = dir;
    replayFrame = 0;
    replayPlaying = false;
    polyscope::removeAllStructures();
    drawBasin(replay->info.at("solids"));
    showReplayFrame();
    fft_view::fixSceneExtents();  // from the basin and the first frame
  }

  void showReplayFrame() {
    const fft::FluidFrame& f = replay->frames.at(replayFrame);
    drawParticles(f.particles, replay->info.at("spacing").get<double>(), showParticles);
    drawSurface(showSurface ? fft::loadSurfaceFrame(replayDir.string(), replayFrame) : fft::SurfaceMesh{}, showSurface);
    drawBodies(f.bodies);
  }

  // Real-time pacing like fft_app (slow motion when the window cannot keep up).
  void playReplay() {
    framesDue += ImGui::GetIO().DeltaTime * replay->info.at("fps").get<int>();
    if (framesDue < 1) return;
    framesDue = std::min(framesDue - 1, 1.0);
    if (replayFrame + 1 >= int(replay->frames.size())) {
      replayPlaying = false;
      return;
    }
    ++replayFrame;
    showReplayFrame();
  }

  void replayUi() {
    const fft::FluidFrame& f = replay->frames[replayFrame];
    ImGui::TextWrapped("Run %s", replayDir.filename().c_str());
    if (ImGui::Button(replayPlaying ? "Pause" : "Play")) replayPlaying = !replayPlaying, framesDue = 0;
    ImGui::SameLine();
    if (ImGui::SliderInt("frame", &replayFrame, 0, int(replay->frames.size()) - 1)) showReplayFrame();
    if (replayPlaying) playReplay();
    if (ImGui::Checkbox("Water surface", &showSurface)) showReplayFrame();
    ImGui::SameLine();
    if (ImGui::Checkbox("Particles", &showParticles)) showReplayFrame();
    ImGui::Text("Time %.2f s, %zu particles in view, %.2f ms per step", f.time, f.particles.size() / 3, f.msPerStep);
    ImGui::Text("Density error: mean %+.2f%%, worst %.1f%%", 100 * f.meanDensityError, 100 * f.worstDensityError);
    for (size_t b = 0; b < f.bodies.size(); ++b)
      ImGui::Text("%s: z %.3f m, speed %.2f m/s, water force up %.1f N (weight %.1f N)", f.bodies[b].id.c_str(),
                  f.bodies[b].position.z(), f.bodies[b].velocity.norm(), f.bodyForces[b].z(), f.bodies[b].mass * 9.81);
  }

  // ----- window

  void ui() {
    ImGui::PushItemWidth(220);
    try {
      checkWriter();
      ImGui::SeparatorText("Simulate a fluid scene");
      bool busy = recorder || writing;
      ImGui::BeginDisabled(busy);
      if (ImGui::BeginCombo("Scene", scenes.empty() ? "(no fluid scenes)" : scenes[sceneIndex].filename().c_str())) {
        for (int k = 0; k < int(scenes.size()); ++k)
          if (ImGui::Selectable(scenes[k].filename().c_str(), k == sceneIndex)) sceneIndex = k;
        ImGui::EndCombo();
      }
      ImGui::DragFloat("seconds", &seconds, .5f, 1, 120, "%.1f s");
      ImGui::BeginDisabled(!fft::FluidSolver::gpuAvailable());
      ImGui::Checkbox("Run on the GPU", &useGpu);
      ImGui::EndDisabled();
      if (!scenes.empty() && ImGui::CollapsingHeader("Timestep (overrides the scene file)")) {
        if (fileScene.first != scenes[sceneIndex]) fileScene = {scenes[sceneIndex], fft::loadFluidScene(scenes[sceneIndex].string())};
        const fft::FluidScene& file = fileScene.second;
        steps.ui(file.timestep, &file.material, file.fps);
      }
      ImGui::Checkbox("Auto-save runs", &autoSave);
      ImGui::SameLine();
      ImGui::TextDisabled("(otherwise runs/fluid/latest)");
      if (!scenes.empty() && ImGui::Button("Simulate")) startSimulation();
      ImGui::EndDisabled();
      ImGui::Checkbox("Show the water surface while simulating (slower)", &previewSurface);

      if (recorder) {
        continueSimulation();
        if (recorder) {
          const auto& f = recorder->frames.back();
          ImGui::ProgressBar(float(recorder->frames.size()) / recorder->totalFrames, {-1, 0});
          ImGui::Text("%.1f / %.1f s simulated, %.2f ms per step, %.1f s elapsed", f.time, seconds, f.msPerStep,
                      millisecondsSince(simulationStart) / 1000);
        }
      }
      if (writing) {
        ImGui::ProgressBar(float(writtenFrames) / std::max(1, int(framesToWrite)), {-1, 0}, "water surface");
      }

      ImGui::SeparatorText("Runs");
      bool haveLatest = fs::exists(fluidRuns / "latest" / "run.json");
      ImGui::BeginDisabled(busy || !haveLatest || latestSaved);
      if (ImGui::Button(latestSaved || !haveLatest ? "Run saved" : "Save run (keep runs/fluid/latest)")) saveLatest();
      ImGui::EndDisabled();
      if (ImGui::BeginCombo("Run", selectedRun.empty() ? "(choose a run)" : selectedRun.c_str())) {
        for (const auto& name : fft::listFluidRuns(fluidRuns.string())) {
          std::string label = name == "latest" ? "latest (not saved)" : name;
          if (ImGui::Selectable(label.c_str(), name == selectedRun)) selectedRun = name;
        }
        ImGui::EndCombo();
      }
      ImGui::BeginDisabled(selectedRun.empty() || busy);
      if (ImGui::Button("Replay in Polyscope")) openReplay(fluidRuns / selectedRun);
      ImGui::SameLine();
      if (ImGui::Button("Open run in Blender")) {
        launchBlender(fluidRuns / selectedRun, blenderBackground);
        status = blenderBackground ? "Rendering frames into " + (fluidRuns / selectedRun / "render").string()
                                   : "Blender started on " + selectedRun;
      }
      ImGui::EndDisabled();
      ImGui::Checkbox("Blender: render PNG frames in the background (no window)", &blenderBackground);

      if (replay && !recorder) {
        ImGui::SeparatorText("Replay");
        replayUi();
      }
    } catch (const std::exception& e) {
      status = e.what();
      recorder.reset();
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }
};

int usage() {
  std::cerr << "Usage: fft_fluid_render                                   (window)\n"
               "       fft_fluid_render scene.json [--seconds S] [--cpu]  (no window: simulate and save a run)\n";
  return 2;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc > 1) {
      fs::path scene = fs::absolute(argv[1]);
      double seconds = 10;
      bool gpu = true;
      for (int a = 2; a < argc; ++a) {
        std::string arg = argv[a];
        if (arg == "--seconds" && a + 1 < argc) seconds = std::stod(argv[++a]);
        else if (arg == "--cpu") gpu = false;
        else return usage();
      }
      return runWithoutWindow(scene, seconds, gpu);
    }

    App app;
    app.findScenes();
    polyscope::options::programName = "Fruit Fly Town: fluid renderer";
    polyscope::view::upDir = polyscope::UpDir::ZUp;
#if defined(__linux__)
    if (std::getenv("WSL_DISTRO_NAME")) {  // WSLg: NVIDIA via Mesa D3D12, X11 (Wayland path crashes here)
      setenv("GALLIUM_DRIVER", "d3d12", 0);
      setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA", 0);
      glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
    }
#endif
    polyscope::init();
    polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
    polyscope::options::groundPlaneHeight = 0;
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
