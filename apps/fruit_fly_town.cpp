// Fruit Fly Town: edit the scene in C++, then render it with Polyscope (live) or Blender.
#include "fft/io/FluidSceneIO.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/io/WaterFrames.hpp"
#include "fft/model/Simulation.hpp"
#include "replay_view.hpp"
#include "shot_list.hpp"
#include "scene_view.hpp"
#include "step_settings.hpp"
#include "world_view.hpp"
#include <chrono>
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using fft::Vec3;

namespace {
const fs::path root = FFT_SOURCE_DIR;
const fs::path runs = root / "runs";

// ---------- Polyscope drawing: apps/scene_view.hpp ----------
using fft_view::boxVertices, fft_view::boxFaces, fft_view::volume, fft_view::color, fft_view::rebuild, fft_view::update;

// ---------- small ImGui helpers (all return true when the user changed the value) ----------
// Drag field for one double; lo/hi clamp the value only when lo < hi.
bool dragD(const char* label, double& v, float speed = .01f, double lo = 0, double hi = 0) {
  bool clamp = lo < hi;
  return ImGui::DragScalar(label, ImGuiDataType_Double, &v, speed, clamp ? &lo : nullptr, clamp ? &hi : nullptr, "%.4g");
}

bool drag3(const char* label, Vec3& v, float speed = .01f) {
  return ImGui::DragScalarN(label, ImGuiDataType_Double, v.data(), 3, speed, nullptr, nullptr, "%.3f");
}

bool combo(const char* label, std::string& value, std::initializer_list<const char*> items) {
  bool changed = false;
  if (ImGui::BeginCombo(label, value.c_str())) {
    for (const char* item : items) {
      if (ImGui::Selectable(item, value == item)) {
        value = item;
        changed = true;
      }
    }
    ImGui::EndCombo();
  }
  return changed;
}

// Text field that commits on Enter.
bool inputText(const char* label, std::string& s) {
  char buf[128];
  std::snprintf(buf, sizeof buf, "%s", s.c_str());
  if (!ImGui::InputText(label, buf, sizeof buf, ImGuiInputTextFlags_EnterReturnsTrue)) return false;
  s = buf;
  return true;
}

// Euler XYZ in degrees (Blender convention: R = Rz * Ry * Rx).
Vec3 toEuler(const Eigen::Quaterniond& q) {
  Vec3 zyx = q.toRotationMatrix().eulerAngles(2, 1, 0);
  return Vec3(zyx.z(), zyx.y(), zyx.x()) * 180 / M_PI;
}
Eigen::Quaterniond fromEuler(const Vec3& degrees) {
  Vec3 r = degrees * M_PI / 180;
  Eigen::AngleAxisd z(r.z(), Vec3::UnitZ()), y(r.y(), Vec3::UnitY()), x(r.x(), Vec3::UnitX());
  return Eigen::Quaterniond(z * y * x);
}

// base-1, base-2, ... : the first name for which taken(name) is false.
template <class Taken>
std::string uniqueName(const std::string& base, Taken taken) {
  for (int n = 1;; ++n) {
    std::string name = base + "-" + std::to_string(n);
    if (!taken(name)) return name;
  }
}

// ---------- starting Blender ----------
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

// ---------- application state ----------
struct App {
  fs::path scenePath;
  fft::Scene scene;         // the edited start state; the simulation runs on its own copy
  std::vector<Vec3> euler;  // per-body rotation shown in the editor, in degrees
  char bodySearch[64] = "";  // Bodies panel: show only ids containing this
  bool bodiesOpen = true;    // the Bodies panel starts open (not with --replay: 70 000 bodies cost time every frame)

  // Polyscope playback
  std::optional<fft::Simulation> sim;  // created on the first Play or Step
  int frame = 1;
  bool playing = false;
  double framesDue = 0;         // real-time pacing: output frames that should have been shown
  bool behindRealTime = false;  // the simulation cannot keep up with the scene's fps

  // The current run: the latest simulation outcome, kept until "Save run" (or auto-save).
  fft::Scene runScene;
  std::string runModule;
  nlohmann::json runFrames = nlohmann::json::array();
  bool runSaved = false;
  bool autoSave = false;

  // Renderer and Blender
  int renderer = 0;              // 0 = Polyscope, 1 = Blender
  std::string module = "all";    // debug: run one physics engine at a time
  bool blenderBackground = false;
  std::string selectedRun;       // folder name under runs/ chosen in the run list

  std::string status;            // last message shown at the bottom of the panel
  std::string savedRunDir;       // folder of the last saved run

  // Replay of a run (no simulation), cameras and video recording: replay_view.hpp
  fft_view::ReplayView replayView;

  // Water and soft fruit of the live simulation (world_view.hpp); the water of the current run
  // is streamed to runFile (runs/.current/water.bin for Play, the run folder for Blender).
  fft_view::WorldView world;
  std::unique_ptr<fft::WaterFrameWriter> waterOut;
  fs::path runWater;                 // the current run's water.bin ("" = the run has no water)
  fft_view::Cohesion liveCohesion;   // live tuning of the running water
  fft_view::EscapedWater liveEscaped;
  double msPerStep = 0;

  // ----- scene and playback

  void load() {
    scene = fft::loadScene(scenePath.string());
    euler.clear();
    for (const auto& b : scene.bodies) euler.push_back(toEuler(b.rotation));
    resetPlayback();
  }

  // Forget the running simulation and redraw the start state. The last run stays savable.
  void resetPlayback() {
    sim.reset();
    waterOut.reset();
    world.lastWater = {};
    playing = false;
    frame = 1;
    framesDue = 0;
    behindRealTime = false;
    rebuild(scene);
  }

  void startRun(nlohmann::json frames) {
    runScene = scene;
    runModule = module;
    runFrames = std::move(frames);
    runSaved = false;
  }

  void startSim() {
    sim.emplace(scene, module);
    startRun(nlohmann::json::array({fft::snapshot(*sim, 1)}));
    runWater.clear();
    if (sim->water) {
      liveCohesion.apply(*sim->water->solver);
      liveEscaped.apply(*sim->water->solver);
      runWater = runs / ".current" / "water.bin";
      fs::create_directories(runWater.parent_path());
      waterOut = std::make_unique<fft::WaterFrameWriter>(runWater.string());
    }
    world.drawLive(*sim);
    if (waterOut) waterOut->append(world.lastWater);
  }

  // Show the next output frame: the physics takes whole steps of `timestep` up to the step
  // nearest to the frame's time (the display never changes the step). Auto-saves at the end.
  void stepPlayback() {
    if (!sim) startSim();
    ++frame;
    long before = sim->steps;
    auto start = std::chrono::steady_clock::now();
    sim->advanceTo((frame - 1.0) / scene.fps);
    if (sim->steps > before)
      msPerStep = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() / double(sim->steps - before);
    runFrames.push_back(fft::snapshot(*sim, frame));
    update(sim->world);
    world.drawLive(*sim);
    if (waterOut) waterOut->append(world.lastWater);
    if (frame == scene.frames && autoSave) saveCurrentRun();
  }

  // Play at the scene's fps in wall-clock time. If simulating a frame takes longer than
  // 1/fps, playback falls behind: every frame is still simulated and shown (slow motion),
  // nothing is skipped and the physics result is the same.
  void playRealTime() {
    constexpr int maxFramesPerDraw = 4;  // keeps the window responsive when behind
    framesDue += ImGui::GetIO().DeltaTime * scene.fps;
    int shown = 0;
    while (framesDue >= 1 && frame < scene.frames && shown < maxFramesPerDraw) {
      stepPlayback();
      framesDue -= 1;
      ++shown;
    }
    behindRealTime = framesDue >= 1 && frame < scene.frames;
    if (behindRealTime) framesDue = 0;  // continue in slow motion instead of rushing to catch up
  }

  // ----- runs on disk

  std::string saveCurrentRun() {
    std::string dir = fft::saveRun(runScene, fft::animationJson(runScene, runModule, runFrames), runs.string());
    if (waterOut) waterOut->flush();
    if (!runWater.empty() && fs::exists(runWater)) {
      fs::copy_file(runWater, fs::path(dir) / "water.bin", fs::copy_options::overwrite_existing);
      runWater = fs::path(dir) / "water.bin";
    }
    runSaved = true;
    savedRunDir = dir;
    status = "Saved run to " + dir;
    return dir;
  }

  // Run folders under runs/ that have both files, newest first.
  std::vector<std::string> savedRuns() const {
    std::vector<std::string> names;
    if (!fs::exists(runs)) return names;
    for (const auto& entry : fs::directory_iterator(runs)) {
      fs::path dir = entry.path();
      bool complete = fs::exists(dir / "scene.json") && fs::file_size(dir / "scene.json") > 0 &&
                      fs::exists(dir / "animation.json") && fs::file_size(dir / "animation.json") > 0;
      if (entry.is_directory() && complete) names.push_back(dir.filename().string());
    }
    std::sort(names.rbegin(), names.rend());
    return names;
  }

  // Start Blender on a run folder, in the background so the editor stays usable.
  void launchBlender(const fs::path& dir) {
    std::string cmd = "WAYLAND_DISPLAY= " + quote(blenderBinary());  // X11: Wayland crashes under WSLg
    cmd += blenderBackground ? " --background" : " --gpu-backend opengl";
    cmd += " --factory-startup --python-exit-code 1 --python " + quote(root / "scripts" / "blender_import.py");
    cmd += " -- " + quote(dir / "scene.json") + " " + quote(dir / "animation.json");
    if (blenderBackground) cmd += " --render " + quote(dir / "render");
    cmd += " > " + quote(dir / "blender.log") + " 2>&1 &";
    if (std::system(cmd.c_str()) != 0) throw std::runtime_error("Could not start Blender");
    status += blenderBackground ? "\nRendering frames into " + (dir / "render").string() : "\nBlender started";
  }

  // Simulate the whole scene and open it in Blender. Without auto-save the files go to
  // runs/latest/, which the next Blender simulation overwrites; "Save run" keeps them.
  void simulateInBlender() {
    fs::path dir = autoSave ? fs::path(fft::newRunDir(runs.string())) : runs / "latest";
    if (!autoSave) fs::remove_all(dir), fs::create_directories(dir);
    startRun(fft::simulate(scene, module, (dir / "water.bin").string())["frames"]);
    runWater = scene.water && fs::exists(dir / "water.bin") ? dir / "water.bin" : fs::path();
    fft::writeRun(runScene, fft::animationJson(runScene, runModule, runFrames), dir.string());
    if (autoSave) {
      runSaved = true, savedRunDir = dir.string();
      status = "Saved run to " + dir.string();
    } else {
      status = "Simulated into runs/latest (not saved)";
    }
    launchBlender(dir);
  }

  void addBody(const std::string& kind, const std::string& shape) {
    fft::Body b;
    b.kind = kind;
    b.shape = shape;
    b.id = uniqueName(kind, [&](const std::string& name) {
      for (const auto& other : scene.bodies)
        if (other.id == name) return true;
      return false;
    });
    b.position = {0, 0, 1};
    if (kind == "fly") {
      b.radius = .08;
      b.mass = .03;
    }
    if (kind == "fruit") {
      b.radius = .3;
      b.mass = .5;
    }
    if (shape == "box") b.size = {1.8, .3, .15};
    scene.bodies.push_back(b);
    euler.push_back(Vec3::Zero());
  }

  // ----- panel sections. Each sets `changed` when the user edits the scene.

  void settingsUi(bool& changed) {
    auto& s = scene;
    changed |= ImGui::InputInt("Frames", &s.frames);
    changed |= ImGui::InputInt("FPS", &s.fps);
    changed |= dragD("Timestep (s)", s.timestep, .0001f, 1e-6, .1);
    int stepsPerSecond = int(std::lround(1 / s.timestep));
    if (ImGui::InputInt("Steps per second", &stepsPerSecond, s.fps, 10 * s.fps, ImGuiInputTextFlags_EnterReturnsTrue)) {
      stepsPerSecond = std::max(s.fps, int(std::lround(double(stepsPerSecond) / s.fps)) * s.fps);
      s.timestep = 1.0 / stepsPerSecond;
      changed = true;
    }
    ImGui::TextDisabled("Any multiple of the fps (Enter); water: see Water > Timestep notes.");
    changed |= drag3("Gravity", s.gravity);
    changed |= dragD("Ground z", s.ground_z);
    changed |= ImGui::SliderInt("Contact iterations", &s.solver_iterations, 1, 100);
    groundMaterialUi(changed);
    changed |= ImGui::Checkbox("Sleeping (freeze bodies at rest)", &s.sleeping);
    changed |= ImGui::Checkbox("Fly steering", &s.enable_fly);
    ImGui::TextDisabled("Fly thrust in multiples of the fly's weight (hover = 1):");
    changed |= dragD("Drifter thrust (x weight)", s.drifter_thrust, .05f, 0, 100);
    changed |= dragD("Drifter damping (1 = no drift)", s.drifter_damping, .01f, .01, 2);
    changed |= dragD("Thruster min flap (x weight)", s.thruster_min_thrust, .05f, 0, 100);
    changed |= dragD("Thruster max flap (x weight)", s.thruster_max_thrust, .05f, 0, 100);
    changed |= dragD("Thruster flap interval (s)", s.thruster_flap_interval, .005f, .01, 10);
    changed |= dragD("Fly vision range (m)", s.fly_vision_range, .05f, 0, 1000);
    changed |= dragD("Fly clear-sight range (m)", s.fly_clear_range, .05f, 0, 1000);
    changed |= dragD("Fly vision noise (m per m)", s.fly_vision_noise, .005f, 0, 10);
    changed |= ImGui::Checkbox("Fruit biting", &s.enable_biting);
    changed |= dragD("Bite rate (m/s)", s.bite_rate, .001f, 0, 10);
    changed |= dragD("Bite reach (m)", s.bite_distance, .001f, 0, 10);
    ImGui::SeparatorText("Soft fruit (FEM)");
    changed |= ImGui::SliderInt("Mesh refinement", &s.fruit_mesh_refinement, 0, 3);
    changed |= ImGui::SliderInt("Mesh layers", &s.fruit_mesh_layers, 1, 6);
    ImGui::TextDisabled("Fruit with a deformable material is a tet-mesh ball (1, 3: 127 vertices, 560 tets).");
  }

  // The scene's water: basin, water block, fountain and PBF settings (saved with the scene).
  void waterUi(bool& changed) {
    bool has = scene.water.has_value();
    if (ImGui::Checkbox(scene.lakeTerrain ? "River and lake water" : "Water (basin with a fountain)", &has)) {
      if (has && scene.lakeTerrain) scene.water = fft::loadScene((root / "scenes" / "four_rivers.json").string()).water;
      else if (has) scene.water = fft::loadFluidScene((root / "scenes" / "fountain.json").string());
      else scene.water.reset();
      changed = true;
    }
    if (!scene.water) {
      if (!scene.lakeTerrain) ImGui::TextDisabled("Adds the fountain basin of fft_fluid at the origin (scenes/fountain.json).");
      return;
    }
    auto& w = *scene.water;
    w.fps = scene.fps, w.timestep = scene.timestep, w.gravity = scene.gravity, w.groundZ = scene.ground_z;
    changed |= ImGui::Checkbox("Water on the GPU (if available)", &scene.water_on_gpu);
    ImGui::SeparatorText("Water block and particles");
    if (!scene.lakeTerrain) {
      changed |= drag3("Water block min", w.waterMin);
      changed |= drag3("Water block max", w.waterMax);
    }
    double h = w.material.smoothing_radius;
    const double kSmallestH = scene.lakeTerrain ? .4 : .03, kLargestH = scene.lakeTerrain ? 1. : .15;
    if (ImGui::SliderScalar("Particle size h (m)", ImGuiDataType_Double, &h, &kSmallestH, &kLargestH, "%.3f") && h > 0) {
      w.tuning.relaxation *= std::pow(w.material.smoothing_radius / h, 2);  // epsilon ~ 1/h^2 (as fft_fluid)
      w.material.smoothing_radius = h;
      changed = true;
    }
    double spacing = h / 2, volume = (w.waterMax - w.waterMin).prod();
    if (scene.lakeTerrain) ImGui::TextDisabled("River and lake particle spacing: %.3f m", spacing);
    else ImGui::TextDisabled("Spacing %.3f m, about %.0f k particles; epsilon follows (h0/h)^2.", spacing, volume / std::pow(spacing, 3) / 1000);
    changed |= ImGui::SliderInt("PBF iterations per step", &w.material.iterations, 1, 16);
    changed |= dragD("XSPH viscosity c (per step)", w.material.viscosity, .001f, 0, .5);
    int steps = int(std::lround(1 / scene.timestep)), perSecond = steps * w.material.iterations;
    ImGui::Text("%d steps/s x %d iterations = %d constraint iterations per second", steps, w.material.iterations, perSecond);
    if (steps > 600)
      ImGui::TextColored({1, .6f, .2f, 1}, "Above 600 steps/s the water is not well behaved (docs/USER_GUIDE.md, \"Sticky water and cohesion\").");
    else if (perSecond < 480)
      ImGui::TextColored({1, .6f, .2f, 1}, "Few iterations per second: the water compresses (~10%% at 240/s). Raise them.");
    if (scene.lakeTerrain) ImGui::TextDisabled("The lakebed drain returns water to four river heads.");
    else {
      ImGui::SeparatorText("Fountain");
      changed |= ImGui::Checkbox("Fountain on", &w.fountain.enabled);
      changed |= drag3("Nozzle", w.fountain.nozzle);
      changed |= dragD("Jet speed (m/s)", w.fountain.speed, .05f, 0, 20);
      changed |= dragD("Jet radius (m)", w.fountain.radius, .005f, .01, 1);
      ImGui::TextDisabled(w.hasDrain ? "Drain open: water through the grate is pumped back by the fountain." : "No drain: the fountain has no water to pump.");
    }
    if (ImGui::TreeNode("PBF tuning and coupling")) {
      auto& t = w.tuning;
      changed |= dragD("epsilon (relaxation)", t.relaxation, 10, 0, 1e7);
      changed |= dragD("k (artificial pressure)", t.tensileStrength, 1e-5f, 0, 1);
      changed |= dragD("delta q (x h)", t.tensileDistance, .01f, 0, 1);
      changed |= ImGui::SliderInt("n", &t.tensileExponent, 1, 8);
      changed |= dragD("water -> body share", t.bodyCoupling, .01f, 0, 1);
      changed |= dragD("cohesion", t.cohesion, .01f, 0, 1);
      changed |= dragD("cohesion: dt exponent p", t.cohesionExponent, .1f, 0, 4);
      changed |= dragD("ground friction mu (water)", t.groundFriction, .01f, 0, 2);
      changed |= dragD("soft fruit particle density", t.deformableSampling, .05f, 1, 3);
      changed |= dragD("remove water beyond (m, -1 off)", w.removeWaterBeyond, .01f, -1, 100);
      ImGui::TextDisabled("Details: docs/USER_GUIDE.md, sections on the fluid lab (the same water).");
      ImGui::TreePop();
    }
  }

  // The ground's material: a RIGID material, or none (a body on the ground then uses its own
  // friction and restitution). Its values are edited under Materials, like every material.
  void groundMaterialUi(bool& changed) {
    auto& s = scene;
    const char* none = "(each body's own values)";
    if (ImGui::BeginCombo("Ground material", s.ground_material.empty() ? none : s.ground_material.c_str())) {
      if (ImGui::Selectable(none, s.ground_material.empty())) {
        s.ground_material.clear();
        changed = true;
      }
      for (const auto& [name, m] : s.materials)
        if (std::holds_alternative<fft::RigidMaterial>(m) && ImGui::Selectable(name.c_str(), s.ground_material == name)) {
          s.ground_material = name;
          changed = true;
        }
      ImGui::EndCombo();
    }
    if (s.ground_material.empty()) {
      if (ImGui::Button("+ ground_mat")) {
        auto taken = [&](const std::string& n) { return s.materials.contains(n); };
        s.ground_material = taken("ground_mat") ? uniqueName("ground_mat", taken) : "ground_mat";
        s.materials[s.ground_material] = fft::RigidMaterial{};
        changed = true;
      }
    } else {
      ImGui::TextDisabled("Its friction, restitution and rolling resistance: Materials > %s", s.ground_material.c_str());
    }
  }

  bool materialPicker(fft::Body& b) {
    bool changed = false;
    if (ImGui::BeginCombo("Material", b.material.empty() ? "(none)" : b.material.c_str())) {
      if (ImGui::Selectable("(none)", b.material.empty())) {
        b.material.clear();
        changed = true;
      }
      for (const auto& [name, m] : scene.materials) {
        if (ImGui::Selectable(name.c_str(), b.material == name)) {
          b.material = name;
          changed = true;
        }
      }
      ImGui::EndCombo();
    }
    return changed;
  }

  // Fields of one body. Returns true if the user pressed Delete.
  bool bodyEditor(fft::Body& b, Vec3& eulerDegrees, bool& changed) {
    std::string id = b.id;
    if (inputText("ID (Enter)", id) && !id.empty()) {
      b.id = id;
      changed = true;
    }
    changed |= combo("Kind", b.kind, {"rigid", "fruit", "fly"});
    changed |= combo("Shape", b.shape, {"box", "sphere"});
    if (b.kind == "fly") changed |= combo("Fly type", b.fly_type, {"thruster", "drifter"});
    changed |= materialPicker(b);
    changed |= ImGui::Checkbox("Fixed", &b.fixed);
    changed |= drag3("Position", b.position);
    if (drag3("Rotation (deg)", eulerDegrees, .5f)) {
      b.rotation = fromEuler(eulerDegrees);
      changed = true;
    }
    if (b.shape == "box") changed |= drag3("Size", b.size);
    else changed |= dragD("Radius", b.radius, .005f, 1e-4, 100);
    changed |= dragD("Mass (kg)", b.mass, .01f, 1e-6, 1e6);
    ImGui::TextDisabled("Mass is this body's own (volume %.4g m^3, i.e. %.0f kg/m^3).", volume(b), b.mass / volume(b));
    if (!b.material.empty()) {
      const auto& m = scene.materials.at(b.material);
      double density = std::holds_alternative<fft::RigidMaterial>(m) ? std::get<fft::RigidMaterial>(m).density
                       : std::holds_alternative<fft::DeformableMaterial>(m) ? std::get<fft::DeformableMaterial>(m).density : 0;
      if (std::holds_alternative<fft::DeformableMaterial>(m))
        ImGui::TextDisabled(b.kind == "fruit" && b.shape == "sphere" ? "Soft fruit: simulated as an FEM mesh; its mass comes from the material's density."
                                                                     : "A deformable material needs kind fruit and shape sphere.");
      if (density > 0 && ImGui::Button("Mass = material density x volume")) {
        b.mass = density * volume(b);
        changed = true;
      }
    }

    // A solid material supplies friction and restitution, so only show them without one.
    bool hasSolidMaterial = !b.material.empty() && std::holds_alternative<fft::RigidMaterial>(scene.materials.at(b.material));
    if (!hasSolidMaterial) {
      changed |= dragD("Friction (kinetic)", b.friction, .01f, 0, 10);
      changed |= dragD("Static friction", b.static_friction, .01f, 0, 10);
      changed |= dragD("Restitution", b.restitution, .01f, 0, 1);
      changed |= dragD("Rolling resistance", b.rolling_resistance, .001f, 0, 1);
    }
    changed |= drag3("Velocity", b.velocity);
    changed |= drag3("Angular velocity", b.angular_velocity);
    return ImGui::Button("Delete");
  }

  void bodiesUi(bool& changed) {
    auto addButton = [&](const char* label, const char* kind, const char* shape) {
      if (ImGui::Button(label)) {
        addBody(kind, shape);
        changed = true;
      }
    };
    addButton("+ Box", "rigid", "box");
    ImGui::SameLine();
    addButton("+ Sphere", "rigid", "sphere");
    ImGui::SameLine();
    addButton("+ Fruit", "fruit", "sphere");
    ImGui::SameLine();
    if (ImGui::Button("+ Soft fruit")) {
      if (!scene.materials.contains("fruit_flesh")) {
        fft::DeformableMaterial flesh;
        flesh.density = 700, flesh.youngs_modulus = 1e5;
        scene.materials["fruit_flesh"] = flesh;
      }
      addBody("fruit", "sphere");
      auto& b = scene.bodies.back();
      b.material = "fruit_flesh", b.radius = .12, b.mass = 700 * volume(b);
      changed = true;
    }
    ImGui::SameLine();
    addButton("+ Fly", "fly", "sphere");

    // Search by id, then folders: kind > shape > material, and for large groups the id prefix
    // (the part before the first '-', e.g. a building or a district of a generated town).
    ImGui::InputTextWithHint("##search", "search body id", bodySearch, sizeof bodySearch);
    std::string search = bodySearch;
    using Ids = std::vector<size_t>;
    std::map<std::string, std::map<std::string, std::map<std::string, Ids>>> folders;
    size_t shown = 0;
    for (size_t i = 0; i < scene.bodies.size(); ++i) {
      const auto& b = scene.bodies[i];
      if (!search.empty() && b.id.find(search) == std::string::npos) continue;
      folders[b.kind][b.shape][b.material.empty() ? "(no material)" : b.material].push_back(i);
      ++shown;
    }
    if (!search.empty()) ImGui::TextDisabled("%zu of %zu bodies match", shown, scene.bodies.size());

    long remove = -1;
    auto folder = [&](const std::string& label, size_t count) {
      if (!search.empty()) ImGui::SetNextItemOpen(true, ImGuiCond_Always);  // show the matches
      return ImGui::TreeNode(label.c_str(), "%s  (%zu)", label.c_str(), count);
    };
    auto bodyNodes = [&](const Ids& ids) {
      for (size_t i : ids) {
        auto& b = scene.bodies[i];
        ImGui::PushID(int(i));
        if (ImGui::TreeNode("body", "%s", b.id.c_str())) {
          if (bodyEditor(b, euler[i], changed)) remove = long(i);
          ImGui::TreePop();
        }
        ImGui::PopID();
      }
    };
    auto count = [](const auto& m) {
      size_t n = 0;
      for (const auto& [k, v] : m) n += v.size();
      return n;
    };
    for (const auto& [kind, shapes] : folders) {
      size_t inKind = 0;
      for (const auto& [shape, mats] : shapes) inKind += count(mats);
      if (!folder(kind, inKind)) continue;
      for (const auto& [shape, mats] : shapes) {
        if (folder(shape, count(mats))) {
          for (const auto& [material, ids] : mats) {
            if (!folder(material, ids.size())) continue;
            std::map<std::string, Ids> byPrefix;
            for (size_t i : ids) byPrefix[scene.bodies[i].id.substr(0, scene.bodies[i].id.find('-'))].push_back(i);
            if (ids.size() > 30 && byPrefix.size() > 1) {
              for (const auto& [prefix, sub] : byPrefix)
                if (folder(prefix, sub.size())) {
                  bodyNodes(sub);
                  ImGui::TreePop();
                }
            } else {
              bodyNodes(ids);
            }
            ImGui::TreePop();
          }
          ImGui::TreePop();
        }
      }
      ImGui::TreePop();
    }
    if (remove >= 0) {
      scene.bodies.erase(scene.bodies.begin() + remove);
      euler.erase(euler.begin() + remove);
      changed = true;
    }
  }

  static const char* materialType(const fft::Material& m) {
    if (std::holds_alternative<fft::RigidMaterial>(m)) return "solid";
    if (std::holds_alternative<fft::FluidMaterial>(m)) return "fluid";
    return "deformable";
  }

  void materialFields(fft::Material& m, bool& changed) {
    if (auto* r = std::get_if<fft::RigidMaterial>(&m)) {
      changed |= dragD("Density (kg/m^3)", r->density, 1, 1e-6, 1e5);
      changed |= dragD("Friction (kinetic)", r->friction, .01f, 0, 10);
      changed |= dragD("Static friction", r->static_friction, .01f, 0, 10);
      changed |= dragD("Restitution", r->restitution, .01f, 0, 1);
      changed |= dragD("Rolling resistance", r->rolling_resistance, .001f, 0, 1);
    } else if (auto* f = std::get_if<fft::FluidMaterial>(&m)) {
      changed |= dragD("Rest density", f->rest_density, 1, 1e-6, 1e5);
      changed |= dragD("Viscosity", f->viscosity, .001f, 0, 10);
      changed |= dragD("Kernel radius", f->smoothing_radius, .001f, 1e-6, 10);
      changed |= ImGui::SliderInt("Iterations", &f->iterations, 1, 50);
      ImGui::TextDisabled("Not used by bodies: the scene's water is set under Water (and below).");
    } else if (auto* d = std::get_if<fft::DeformableMaterial>(&m)) {
      changed |= dragD("Density", d->density, 1, 1e-6, 1e5);
      changed |= dragD("Young's modulus (Pa)", d->youngs_modulus, 1000, 1, 1e10);
      changed |= dragD("Poisson ratio", d->poisson_ratio, .005f, 0, .49);
      changed |= dragD("Damping (s)", d->damping, .001f, 0, 10);
      changed |= dragD("Mass damping (1/s)", d->mass_damping, .01f, 0, 100);
      changed |= dragD("Yield strength (Pa)", d->yield_strength, 100, 0, 1e9);
      changed |= dragD("Hardening (Pa)", d->hardening, 100, 0, 1e9);
      changed |= dragD("Friction", d->friction, .01f, 0, 10);
      ImGui::TextDisabled("Soft fruit: a fruit body with this material is an FEM mesh (corotational).");
    }
  }

  void materialsUi(bool& changed) {
    auto addButton = [&](const char* label, const char* base, fft::Material m) {
      if (!ImGui::Button(label)) return;
      std::string name = uniqueName(base, [&](const std::string& n) { return scene.materials.contains(n); });
      scene.materials[name] = m;
      changed = true;
    };
    addButton("+ Solid", "solid", fft::RigidMaterial{});
    ImGui::SameLine();
    addButton("+ Deformable (soft fruit)", "deformable", fft::DeformableMaterial{});
    if (scene.water && ImGui::TreeNode("scene water  (fluid, the Water section)")) {
      auto& m = scene.water->material;
      changed |= dragD("Rest density (kg/m^3)", m.rest_density, 1, 1, 1e5);
      changed |= dragD("Viscosity (XSPH c)", m.viscosity, .001f, 0, .5);
      changed |= ImGui::SliderInt("Iterations", &m.iterations, 1, 16);
      ImGui::TextDisabled("Particle size, fountain and tuning: Water.");
      ImGui::TreePop();
    }

    for (auto it = scene.materials.begin(); it != scene.materials.end();) {
      auto& [name, m] = *it;
      bool remove = false;
      ImGui::PushID(name.c_str());
      bool isGround = name == scene.ground_material;
      if (ImGui::TreeNode("material", "%s  (%s%s)", name.c_str(), materialType(m), isGround ? ", ground" : "")) {
        materialFields(m, changed);
        if (auto* r = std::get_if<fft::RigidMaterial>(&m)) {
          int users = 0;
          for (const auto& b : scene.bodies) users += b.material == name;
          ImGui::TextDisabled("The solver does not use density: every body has its own mass.");
          if (users > 0 && ImGui::Button(("Set the mass of its " + std::to_string(users) + " bodies = density x volume").c_str())) {
            for (auto& b : scene.bodies)
              if (b.material == name) b.mass = r->density * volume(b);
            changed = true;
          }
        }
        remove = ImGui::Button("Delete");
        ImGui::TreePop();
      }
      ImGui::PopID();

      if (!remove) {
        ++it;
        continue;
      }
      for (auto& b : scene.bodies)
        if (b.material == name) b.material.clear();
      if (scene.ground_material == name) scene.ground_material.clear();
      it = scene.materials.erase(it);
      changed = true;
    }
  }

  void polyscopeControls() {
    if (replayView.replay.active) {
      ImGui::TextDisabled("Replaying a run (see Replay, camera and video below)");
      return;
    }
    if (ImGui::Button(playing ? "Pause" : "Play")) {
      if (!sim) startSim();
      playing = !playing;
    }
    ImGui::SameLine();
    bool step = ImGui::Button("Step");
    ImGui::SameLine();
    if (ImGui::Button("Reset")) resetPlayback();

    if (step && frame < scene.frames) stepPlayback();
    if (playing) playRealTime();
    if (frame >= scene.frames) playing = false;

    ImGui::Text("Frame %d / %d  (%.2f s of %.2f s)", frame, scene.frames, (frame - 1.0) / scene.fps,
                (scene.frames - 1.0) / scene.fps);
    if (sim) ImGui::Text("Physics: step %ld, t = %.4f s (dt = %.4g s), %.2f ms per step", sim->steps, sim->time(), scene.timestep, msPerStep);
    if (playing && behindRealTime) ImGui::TextColored({1, .6f, .2f, 1}, "Slower than real time: playing in slow motion");
  }

  void renderUi() {
    ImGui::RadioButton("Polyscope (debug)", &renderer, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Blender (RTX)", &renderer, 1);
    if (combo("Module", module, {"all", "rigid", "fly", "fruit", "fluid", "deformable"})) resetPlayback();

    if (renderer == 0) polyscopeControls();
    else if (ImGui::Button("Simulate and open in Blender")) simulateInBlender();
  }

  void runsUi() {
    ImGui::Checkbox("Auto-save runs", &autoSave);
    ImGui::SameLine();
    ImGui::TextDisabled("(otherwise only Save run saves)");

    bool haveRun = runFrames.size() > 1;
    ImGui::BeginDisabled(!haveRun || runSaved);
    std::string saveLabel = runSaved ? "Run saved" : "Save run (" + std::to_string(runFrames.size()) + " frames)";
    if (ImGui::Button(saveLabel.c_str())) saveCurrentRun();
    ImGui::EndDisabled();

    // Pick any saved run (or runs/latest) and open it in Blender without simulating again.
    if (ImGui::BeginCombo("Run", selectedRun.empty() ? "(choose a saved run)" : selectedRun.c_str())) {
      for (const auto& name : savedRuns()) {
        std::string label = name == "latest" ? "latest (not saved)" : name;
        if (ImGui::Selectable(label.c_str(), name == selectedRun)) selectedRun = name;
      }
      ImGui::EndCombo();
    }
    ImGui::BeginDisabled(selectedRun.empty());
    if (ImGui::Button("Open run in Blender")) {
      status = "Opening " + selectedRun;
      launchBlender(runs / selectedRun);
    }
    ImGui::EndDisabled();
    ImGui::Checkbox("Blender: render PNG frames in the background (no window)", &blenderBackground);
  }

  // The running (or replayed) water: what is drawn, its density error, the coupled bodies and the
  // live tuning (not saved: the Water section holds the scene's values).
  void liveWaterUi() {
    if (replayView.replay.active) {
      replayView.replay.world.panel(nullptr);
      return;
    }
    world.panel(&*sim);
    if (sim->soft) {
      ImGui::Text("Soft fruit: %zu", sim->soft->fruits.size());
      for (const auto& f : sim->soft->fruits)
        ImGui::TextDisabled("  %s: radius %.3f m, mass %.2f kg, height %.0f%% of its diameter", sim->world.bodies[f.body].id.c_str(),
                            f.radius, f.mesh.totalMass(), 100 * f.mesh.extent(2) / (2 * f.radius));
    }
    if (!sim->water) return;
    auto& water = *sim->water;
    auto& solver = *water.solver;
    ImGui::Text("Water: %zu particles (%zu in the drain), %s", solver.size(), solver.drainedCount(),
                solver.device() == fft::FluidSolver::Device::Gpu ? "GPU" : "CPU");
    ImGui::Text("Bodies coupled with the water now: %zu (of those near the basin, at most 64)", water.coupled.size());
    for (size_t k = 0; k < water.coupled.size(); ++k)
      ImGui::TextDisabled("  %s: water force up %.1f N (weight %.1f N)", sim->world.bodies[water.coupled[k]].id.c_str(),
                          solver.bodyForce(k).z(), sim->world.bodies[water.coupled[k]].mass * -scene.gravity.z());
    if (ImGui::TreeNode("Live tuning (not saved)")) {
      if (!scene.lakeTerrain) ImGui::Checkbox("Fountain on", &water.fountain->enabled());
      auto& t = solver.tuning;
      dragD("epsilon (relaxation)", t.relaxation, 10, 0, 1e7);
      dragD("k (artificial pressure)", t.tensileStrength, 1e-5f, 0, 1);
      dragD("water -> body share", t.bodyCoupling, .01f, 0, 1);
      liveCohesion.ui(solver, scene.timestep);
      liveEscaped.ui(solver);
      ImGui::TreePop();
    }
  }

  // Replay a run in Polyscope without simulating; cameras; video recording.
  void replayUi() {
    fft_view::Replay& r = replayView.replay;
    if (!r.active) {
      ImGui::BeginDisabled(runFrames.size() < 2);
      if (ImGui::Button("Replay the current run")) {
        playing = false;
        if (waterOut) waterOut->flush();
        r.open(runScene, runFrames, runSaved ? fs::path(savedRunDir) : fs::path(), runSaved ? fs::path(savedRunDir).filename().string() : "the current run", runWater);
        replayView.loadCamera();
      }
      ImGui::EndDisabled();
      ImGui::SameLine();
      ImGui::BeginDisabled(selectedRun.empty());
      if (ImGui::Button("Replay the selected run")) {
        fs::path dir = runs / selectedRun;
        playing = false;
        r.open(fft::loadScene((dir / "scene.json").string()), dir);
        replayView.loadCamera();
      }
      ImGui::EndDisabled();
      ImGui::TextDisabled("Shows the saved frames again: no simulation, any speed, scrubbing,");
      ImGui::TextDisabled("cameras (fixed, path, follow, first person) and video recording.");
      ImGui::TextDisabled("Current run = the last Play in Polyscope; a saved run: choose it under Runs.");
      return;
    }
    if (!replayView.video.recorder.active && ImGui::Button("Back to editing")) {
      replayView.close();
      resetPlayback();
      return;
    }
    replayView.panel([&] { return fs::path(runSaved ? savedRunDir : saveCurrentRun()); });
  }

  // fft_app --replay: the run's scene becomes the edited scene (not drawn for editing), and the
  // run opens in the replay, playing and looping, with the mouse camera on the whole lake.
  void startReplay(const fs::path& dir, int waterDetail) {
    scenePath = dir / "scene.json";
    scene = fft::loadScene(scenePath.string());
    euler.clear();
    for (const auto& b : scene.bodies) euler.push_back(toEuler(b.rotation));
    bodiesOpen = false;
    fft_view::Replay& r = replayView.replay;
    r.water.setStride(waterDetail);
    r.open(scene, dir);
    replayView.loadCamera();
    replayView.video.camera.mode = fft_view::CameraRig::Free;
    r.playing = r.loop = true;
    startView();
  }
  // From the south-east, looking at the centre of the lake (z up): the whole scene in view.
  static void startView() {
    auto [lo, hi] = polyscope::state::boundingBox;
    float size = std::max(10.f, std::max(hi.x - lo.x, hi.y - lo.y));
    glm::vec3 centre((lo.x + hi.x) / 2, (lo.y + hi.y) / 2, 0);
    fft_view::applyShot(centre + glm::vec3(.65f, -.65f, .42f) * size, centre, 45);
  }

  // Called by Polyscope once per drawn frame.
  void ui() {
    ImGui::PushItemWidth(220);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
      replayView.tick(ImGui::GetIO().DeltaTime);
      if (ImGui::Button("Save scene")) {
        fft::saveScene(scene, scenePath.string());
        status = "Saved scene";
      }
      ImGui::SameLine();
      if (ImGui::Button("Reload")) {
        load();
        status = "Reloaded";
      }

      bool changed = false;
      if (ImGui::CollapsingHeader("Settings")) settingsUi(changed);
      if (ImGui::CollapsingHeader("Materials")) materialsUi(changed);
      if (ImGui::CollapsingHeader("Water")) waterUi(changed);
      if (ImGui::CollapsingHeader("Bodies", bodiesOpen ? ImGuiTreeNodeFlags_DefaultOpen : 0)) bodiesUi(changed);
      if (changed) {
        if (replayView.replay.active) replayView.close();  // editing the scene ends a replay
        resetPlayback();
        status.clear();
      }

      ImGui::SeparatorText("Renderer");
      renderUi();
      if ((sim && (sim->water || sim->soft)) || (replayView.replay.active && replayView.replay.water.has()))
        if (ImGui::CollapsingHeader("Water and soft fruit (live)", ImGuiTreeNodeFlags_DefaultOpen)) liveWaterUi();
      ImGui::SeparatorText("Runs");
      runsUi();
      if (ImGui::CollapsingHeader("Replay, camera and video", ImGuiTreeNodeFlags_DefaultOpen)) replayUi();
    } catch (const std::exception& e) {
      status = e.what();
      playing = false;
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }
};
}  // namespace

namespace {
// fft_app --replay RUN --replay-benchmark N: shows N frames from the start (0: the whole run), one
// after the other, with the fixed start view, then prints how long each part took and exits.
// Runs without a window (Polyscope's EGL backend) when it can.
struct ReplayBenchmark {
  int frames = -1;  // < 0: off
  fs::path screenshot;
  int phase = 0;    // 0: wait for the water in memory, 1: playing, 2: done
  int done = 0;
  std::chrono::steady_clock::time_point opened, started, previous;
  double sum[5] = {}, max[5] = {};  // bodies, meshes, water read, water draw, whole drawn frame

  void tick(App& app) {
    using Clock = std::chrono::steady_clock;
    auto ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    fft_view::Replay& r = app.replayView.replay;
    r.playing = false;
    auto now = Clock::now();
    if (phase == 0) {
      if (r.water.has() && r.water.stride() > 1 && r.water.preloaded() < r.water.frames()) return;
      if (r.water.stride() > 1) std::printf("water in memory %.1f s after the start (detail 1/%d)\n", ms(opened, now) / 1000, r.water.stride());
      std::printf("view for Blender: %s (window %dx%d, vertical fov %.1f deg)\n", fft_view::ReplayView::blenderCamera().c_str(),
                  polyscope::view::windowWidth, polyscope::view::windowHeight, polyscope::view::getVerticalFieldOfViewDegrees());
      if (frames == 0 || frames > r.last()) frames = r.last();
      phase = 1, started = previous = now;
      r.show(0);
      return;
    }
    if (phase != 1) return;
    double whole = ms(previous, now);
    previous = now;
    if (done > 0) {  // the frame shown last time has been drawn now
      const auto& t = r.timing;
      double part[5] = {t.bodies, t.meshes, t.waterRead, t.waterDraw, whole};
      for (int i = 0; i < 5; ++i) sum[i] += part[i], max[i] = std::max(max[i], part[i]);
    }
    if (done == frames / 2 && !screenshot.empty()) {
      polyscope::ScreenshotOptions options;
      options.transparentBackground = false;
      polyscope::screenshot(screenshot.string(), options);
      started += Clock::now() - now, previous = Clock::now();  // not counted
    }
    if (done == frames) {
      double seconds = ms(started, now) / 1000;
      const char* names[] = {"bodies (poses applied)", "meshes (boxes to Polyscope)", "water read", "water draw (to Polyscope)",
                             "whole frame (incl. render + UI)"};
      std::printf("replay benchmark: %d frames of %s, %zu water points + %zu spray drawn (detail 1/%d), window %dx%d\n", frames,
                  r.label.c_str(), r.world.lastWater.size(), r.world.lastWater.parcels(), std::max(1, r.water.stride()),
                  polyscope::view::windowWidth, polyscope::view::windowHeight);
      for (int i = 0; i < 5; ++i) std::printf("  %-32s mean %7.2f ms   max %7.2f ms\n", names[i], sum[i] / frames, max[i]);
      std::printf("  achieved %.1f frames/s (real time: %.0f)\n", frames / seconds, r.fps());
      std::fflush(stdout);
      phase = 2;
      polyscope::unshow();
      return;
    }
    r.show(r.frame + 1);
    ++done;
  }
};

int usage() {
  std::cerr << "Usage: fft_app [scene.json]\n"
               "       fft_app --replay RUN [--water-detail K] [--replay-benchmark N [--screenshot FILE.png]]\n"
               "       fft_app --replay RUN --record-shots SHOTS.json --video-dir DIR [--only NAME] [--watch] [--water-detail K]\n"
               "  RUN: a run folder (scene.json, animation.json, water.bin) or a name under runs/\n"
               "  K: draw every K-th water particle (1, 2, 4, 8, 16; default 8)\n"
               "  N: play N frames (0: the whole run) with a fixed camera, print the timing, exit\n"
               "  SHOTS.json: shots to record without a window into DIR/<name>.mp4 (+ <name>.camera.json), then exit;\n"
               "    --only: just that shot; --watch: keep running and re-record shots that change in the file\n";
  return 2;
}
}  // namespace

int main(int argc, char** argv) {
  App app;
  fs::path scenePath = root / "scenes" / "contact_lab.json", replayRun;
  int waterDetail = 8;
  ReplayBenchmark benchmark;
  fft_view::ShotList shots;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    bool hasValue = i + 1 < argc;
    if (a == "--replay" && hasValue) replayRun = argv[++i];
    else if (a == "--water-detail" && hasValue) waterDetail = std::atoi(argv[++i]);
    else if (a == "--replay-benchmark" && hasValue) benchmark.frames = std::atoi(argv[++i]);
    else if (a == "--screenshot" && hasValue) benchmark.screenshot = argv[++i];
    else if (a == "--record-shots" && hasValue) shots.file = argv[++i];
    else if (a == "--video-dir" && hasValue) shots.dir = argv[++i];
    else if (a == "--only" && hasValue) shots.only = argv[++i];
    else if (a == "--watch") shots.watch = true;
    else if (a.starts_with("-") || i != 1 || argc != 2) return usage();
    else scenePath = a;
  }
  if ((benchmark.frames >= 0 || !benchmark.screenshot.empty()) && replayRun.empty()) return usage();
  if (waterDetail < 1 || waterDetail > 16 || benchmark.frames < -1) return usage();
  bool recordShots = !shots.file.empty();
  if (recordShots != !shots.dir.empty() || (!recordShots && (!shots.only.empty() || shots.watch)) || (recordShots && replayRun.empty()) ||
      (recordShots && benchmark.frames >= 0))
    return usage();
  if (recordShots) {
    try {
      shots.load();  // before the window: its size is the video's
    } catch (const std::exception& e) {
      std::cerr << e.what() << '\n';
      return 1;
    }
  }
  if (!replayRun.empty()) {  // a folder anywhere, else a name under runs/
    if (!fs::is_directory(replayRun) && fs::is_directory(runs / replayRun)) replayRun = runs / replayRun;
    replayRun = fs::absolute(replayRun);
    if (!fs::exists(replayRun / "scene.json") || !fs::exists(replayRun / "animation.json")) {
      std::cerr << "Not a run (needs scene.json and animation.json): " << replayRun << '\n';
      return usage();
    }
  }
  app.scenePath = fs::absolute(scenePath);
  try {
    polyscope::options::programName = "Fruit Fly Town";
    polyscope::view::upDir = polyscope::UpDir::ZUp;
#if defined(__linux__)
    if (std::getenv("WSL_DISTRO_NAME")) {  // WSLg: NVIDIA via Mesa D3D12, X11 (Wayland path crashes here)
      setenv("GALLIUM_DRIVER", "d3d12", 0);
      setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA", 0);
      glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
    }
#endif
    if (benchmark.frames >= 0 || recordShots) {  // as fast as it goes, without a window if possible
      polyscope::options::maxFPS = -1;
      polyscope::options::enableVSync = false;
      polyscope::options::usePrefsFile = false;
      polyscope::view::windowWidth = recordShots ? shots.width : 1920, polyscope::view::windowHeight = recordShots ? shots.height : 1080;
      try {
        polyscope::init("openGL3_egl");
      } catch (const std::exception& e) {
        std::cerr << "No EGL (" << e.what() << "): benchmark in a window\n";
        polyscope::init();
      }
    } else {
      polyscope::init();
    }
    if (replayRun.empty()) {
      app.load();
    } else {
      benchmark.opened = std::chrono::steady_clock::now();
      app.startReplay(replayRun, waterDetail);
      std::printf("opened %s in %.1f s\n", replayRun.c_str(),
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - benchmark.opened).count());
      std::fflush(stdout);
    }
    polyscope::state::userCallback = [&] {
      if (benchmark.frames >= 0) benchmark.tick(app);
      if (recordShots) shots.tick(app.replayView);
      app.ui();
    };
    polyscope::show();
    if (benchmark.frames >= 0 || recordShots) polyscope::shutdown();  // before the EGL context goes away
    if (shots.failed) return 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
