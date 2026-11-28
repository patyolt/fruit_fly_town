// Fruit Fly Town: edit the scene in C++, then render it with Polyscope (live) or Blender.
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <polyscope/polyscope.h>
#include <polyscope/group.h>
#include <polyscope/point_cloud.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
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

// ---------- Polyscope drawing ----------
// The 8 corners of a box in world space. Bit 0/1/2 of the index picks -x/+x, -y/+y, -z/+z.
Eigen::MatrixXd boxVertices(const fft::Body& b) {
  Eigen::MatrixXd v(8, 3);
  for (int i = 0; i < 8; ++i) {
    Vec3 corner((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1);
    Vec3 local = corner.cwiseProduct(b.size) / 2;
    v.row(i) = (b.position + b.rotation * local).transpose();
  }
  return v;
}

// Two triangles per box side, indexing the corners from boxVertices().
Eigen::MatrixXi boxFaces() {
  Eigen::MatrixXi f(12, 3);
  f << 0, 2, 3,  0, 3, 1,   // -z
       4, 5, 7,  4, 7, 6,   // +z
       0, 1, 5,  0, 5, 4,   // -y
       2, 6, 7,  2, 7, 3,   // +y
       0, 4, 6,  0, 6, 2,   // -x
       1, 3, 7,  1, 7, 5;   // +x
  return f;
}
// Volume of a body (m^3): box edges multiplied, or 4/3 pi r^3.
double volume(const fft::Body& b) {
  return b.shape == "box" ? b.size.prod() : 4. / 3 * M_PI * b.radius * b.radius * b.radius;
}

glm::vec3 color(const fft::Body& b) {
  if (b.kind == "fruit") return {.85f, .15f, .08f};
  if (b.kind == "fly") return {.1f, .1f, .15f};
  return {.55f, .35f, .18f};
}
void rebuild(const fft::Scene& s) {
  polyscope::removeAllStructures();
  polyscope::removeAllGroups();
  polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
  polyscope::options::groundPlaneHeight = float(s.ground_z);
  // All bodies in one group: Polyscope's "Structures" panel then shows one "bodies" entry
  // (show/hide all) instead of listing every body again; bodies are edited in the right panel.
  polyscope::Group* group = polyscope::createGroup("bodies");
  group->setHideDescendantsFromStructureLists(true)->setShowChildDetails(false);
  for (const auto& b : s.bodies) {
    if (b.shape == "box") {
      auto* mesh = polyscope::registerSurfaceMesh(b.id, boxVertices(b), boxFaces());
      mesh->setSurfaceColor(color(b));
      group->addChildStructure(*mesh);
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* c = polyscope::registerPointCloud(b.id, p);
      c->setPointRadius(b.radius, false);
      c->setPointColor(color(b));
      group->addChildStructure(*c);
    }
  }
  // Polyscope sizes the ground checkerboard (it fades out at ~4 length scales from the
  // centre) by the largest single structure, i.e. one brick. Use the whole scene instead.
  polyscope::options::automaticallyComputeSceneExtents = true;
  polyscope::updateStructureExtents();
  auto [lo, hi] = polyscope::state::boundingBox;
  polyscope::state::lengthScale = std::max(polyscope::state::lengthScale, glm::length(hi - lo));
  polyscope::options::automaticallyComputeSceneExtents = false;
}
void update(const fft::Scene& s) {
  for (const auto& b : s.bodies) {
    if (b.shape == "box") {
      polyscope::getSurfaceMesh(b.id)->updateVertexPositions(boxVertices(b));
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* cloud = polyscope::getPointCloud(b.id);
      cloud->updatePointPositions(p);
      cloud->setPointRadius(b.radius, false);  // fruit shrinks while bitten
      cloud->setEnabled(!b.removed);           // and disappears once eaten
    }
  }
}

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
    startRun(nlohmann::json::array({fft::snapshot(sim->world, 1, sim->time())}));
  }

  // Show the next output frame: the physics takes whole steps of `timestep` up to the step
  // nearest to the frame's time (the display never changes the step). Auto-saves at the end.
  void stepPlayback() {
    if (!sim) startSim();
    ++frame;
    sim->advanceTo((frame - 1.0) / scene.fps);
    runFrames.push_back(fft::snapshot(sim->world, frame, sim->time()));
    update(sim->world);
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
    runSaved = true;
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
    startRun(fft::simulate(scene, module)["frames"]);
    fs::path dir;
    if (autoSave) {
      dir = saveCurrentRun();
    } else {
      dir = runs / "latest";
      fs::remove_all(dir);
      fft::writeRun(runScene, fft::animationJson(runScene, runModule, runFrames), dir.string());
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
    if (!b.material.empty())
      if (auto* r = std::get_if<fft::RigidMaterial>(&scene.materials.at(b.material)))
        if (ImGui::Button("Mass = material density x volume")) {
          b.mass = r->density * volume(b);
          changed = true;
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
      ImGui::TextDisabled("FluidSolver not implemented yet");
    } else if (auto* d = std::get_if<fft::DeformableMaterial>(&m)) {
      changed |= dragD("Density", d->density, 1, 1e-6, 1e5);
      changed |= dragD("Young's modulus (Pa)", d->youngs_modulus, 1000, 1, 1e10);
      changed |= dragD("Poisson ratio", d->poisson_ratio, .005f, 0, .49);
      changed |= dragD("Damping (s)", d->damping, .001f, 0, 10);
      changed |= dragD("Yield strength (Pa)", d->yield_strength, 100, 0, 1e9);
      changed |= dragD("Hardening (Pa)", d->hardening, 100, 0, 1e9);
      ImGui::TextDisabled("Not in this scene yet: try fft_deform / fft_deform_fluid");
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
    addButton("+ Fluid", "fluid", fft::FluidMaterial{});
    ImGui::SameLine();
    addButton("+ Deformable", "deformable", fft::DeformableMaterial{});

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
    if (sim) ImGui::Text("Physics: step %ld, t = %.4f s (dt = %.4g s)", sim->steps, sim->time(), scene.timestep);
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

  // Called by Polyscope once per drawn frame.
  void ui() {
    ImGui::PushItemWidth(220);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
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
      if (ImGui::CollapsingHeader("Bodies", ImGuiTreeNodeFlags_DefaultOpen)) bodiesUi(changed);
      if (changed) {
        resetPlayback();
        status.clear();
      }

      ImGui::SeparatorText("Renderer");
      renderUi();
      ImGui::SeparatorText("Runs");
      runsUi();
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
    std::cerr << "Usage: fft_app [scene.json]\n";
    return 2;
  }
  App app;
  app.scenePath = fs::absolute(argc == 2 ? fs::path(argv[1]) : root / "scenes" / "contact_lab.json");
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
    polyscope::init();
    app.load();
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
