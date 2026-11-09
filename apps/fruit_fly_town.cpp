// Fruit Fly Town: edit the scene in C++, then render it with Polyscope (live) or Blender.
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <polyscope/polyscope.h>
#include <polyscope/point_cloud.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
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
glm::vec3 color(const fft::Body& b) {
  if (b.kind == "fruit") return {.85f, .15f, .08f};
  if (b.kind == "fly") return {.1f, .1f, .15f};
  return {.55f, .35f, .18f};
}
void rebuild(const fft::Scene& s) {
  polyscope::removeAllStructures();
  polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
  polyscope::options::groundPlaneHeight = float(s.ground_z);
  for (const auto& b : s.bodies) {
    if (b.shape == "box") {
      polyscope::registerSurfaceMesh(b.id, boxVertices(b), boxFaces())->setSurfaceColor(color(b));
    } else {
      Eigen::MatrixXd p = b.position.transpose();
      auto* c = polyscope::registerPointCloud(b.id, p);
      c->setPointRadius(b.radius, false);
      c->setPointColor(color(b));
    }
  }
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

  // Polyscope playback
  std::optional<fft::Simulation> sim;  // created on the first Play or Step
  nlohmann::json recorded;             // frames played so far, saved as a run at the last frame
  int frame = 1;
  bool playing = false;

  // Renderer choice
  int renderer = 0;              // 0 = Polyscope, 1 = Blender
  bool blenderBackground = false;
  std::string module = "all";    // debug: run one physics engine at a time

  std::string status;            // last message shown at the bottom of the panel

  // ----- scene and playback state

  void load() {
    scene = fft::loadScene(scenePath.string());
    euler.clear();
    for (const auto& b : scene.bodies) euler.push_back(toEuler(b.rotation));
    resetPlayback();
  }

  // Forget the running simulation and redraw the start state.
  void resetPlayback() {
    sim.reset();
    playing = false;
    frame = 1;
    rebuild(scene);
  }

  void startSim() {
    sim.emplace(scene, module);
    recorded = nlohmann::json::array({fft::snapshot(sim->world, 1)});
  }

  // Advance one output frame, draw it, and save the run once the last frame is reached.
  void stepPlayback() {
    if (!sim) startSim();
    sim->advance(1.0 / scene.fps);
    ++frame;
    recorded.push_back(fft::snapshot(sim->world, frame));
    update(sim->world);
    if (frame == scene.frames) {
      std::string dir = fft::saveRun(scene, fft::animationJson(scene, module, recorded), runs.string());
      status = "Saved run to " + dir;
    }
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
    changed |= ImGui::Checkbox("Fly steering", &s.enable_fly);
    changed |= dragD("Fly max thrust (N)", s.fly_force, .01f, 0, 100);
    changed |= ImGui::Checkbox("Fruit biting", &s.enable_biting);
    changed |= dragD("Bite rate (m/s)", s.bite_rate, .001f, 0, 10);
    changed |= dragD("Bite reach (m)", s.bite_distance, .001f, 0, 10);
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

    // A solid material supplies friction and restitution, so only show them without one.
    bool hasSolidMaterial = !b.material.empty() && std::holds_alternative<fft::RigidMaterial>(scene.materials.at(b.material));
    if (!hasSolidMaterial) {
      changed |= dragD("Friction", b.friction, .01f, 0, 10);
      changed |= dragD("Restitution", b.restitution, .01f, 0, 1);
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

    for (size_t i = 0; i < scene.bodies.size(); ++i) {
      auto& b = scene.bodies[i];
      bool remove = false;
      ImGui::PushID(int(i));
      if (ImGui::TreeNode("body", "%s  (%s, %s)", b.id.c_str(), b.kind.c_str(), b.shape.c_str())) {
        remove = bodyEditor(b, euler[i], changed);
        ImGui::TreePop();
      }
      ImGui::PopID();
      if (remove) {
        scene.bodies.erase(scene.bodies.begin() + i);
        euler.erase(euler.begin() + i);
        changed = true;
        break;
      }
    }
  }

  static const char* materialType(const fft::Material& m) {
    if (std::holds_alternative<fft::RigidMaterial>(m)) return "solid";
    if (std::holds_alternative<fft::FluidMaterial>(m)) return "fluid";
    return "deformable";
  }

  void materialFields(fft::Material& m, bool& changed) {
    if (auto* r = std::get_if<fft::RigidMaterial>(&m)) {
      changed |= dragD("Density", r->density, 1, 1e-6, 1e5);
      changed |= dragD("Friction", r->friction, .01f, 0, 10);
      changed |= dragD("Restitution", r->restitution, .01f, 0, 1);
    } else if (auto* f = std::get_if<fft::FluidMaterial>(&m)) {
      changed |= dragD("Rest density", f->rest_density, 1, 1e-6, 1e5);
      changed |= dragD("Viscosity", f->viscosity, .001f, 0, 10);
      changed |= dragD("Kernel radius", f->smoothing_radius, .001f, 1e-6, 10);
      changed |= ImGui::SliderInt("Iterations", &f->iterations, 1, 50);
      ImGui::TextDisabled("FluidSolver not implemented yet");
    } else if (auto* d = std::get_if<fft::DeformableMaterial>(&m)) {
      changed |= dragD("Density", d->density, 1, 1e-6, 1e5);
      changed |= dragD("Stiffness", d->stiffness, 10, 1e-6, 1e9);
      changed |= dragD("Damping", d->damping, .01f, 0, 100);
      ImGui::TextDisabled("DeformableSolver not implemented yet");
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
      if (ImGui::TreeNode("material", "%s  (%s)", name.c_str(), materialType(m))) {
        materialFields(m, changed);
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
      it = scene.materials.erase(it);
      changed = true;
    }
  }

  void renderUi() {
    ImGui::RadioButton("Polyscope (debug)", &renderer, 0);
    ImGui::SameLine();
    ImGui::RadioButton("Blender (RTX)", &renderer, 1);
    if (combo("Module", module, {"all", "rigid", "fly", "fruit", "fluid", "deformable"})) resetPlayback();

    if (renderer == 1) {
      ImGui::Checkbox("Render in background (no Blender window)", &blenderBackground);
      if (ImGui::Button("Simulate and open in Blender")) runBlender();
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

    if ((playing || step) && frame < scene.frames) stepPlayback();
    if (frame >= scene.frames) playing = false;
    ImGui::Text("Frame %d / %d (saved as a run at the last frame)", frame, scene.frames);
  }

  // Simulates into a new run folder and opens it in Blender. The scene file is not touched.
  void runBlender() {
    fs::path dir = fft::saveRun(scene, fft::simulate(scene, module), runs.string());

    std::string cmd = "WAYLAND_DISPLAY= " + quote(blenderBinary());  // X11: Wayland crashes under WSLg
    cmd += blenderBackground ? " --background" : " --gpu-backend opengl";
    cmd += " --python-exit-code 1 --python " + quote(root / "scripts" / "blender_import.py");
    cmd += " -- " + quote(dir / "scene.json") + " " + quote(dir / "animation.json");
    if (blenderBackground) cmd += " --render " + quote(dir / "render");
    cmd += " > " + quote(dir / "blender.log") + " 2>&1 &";  // run in the background
    if (std::system(cmd.c_str()) != 0) throw std::runtime_error("Could not start Blender");

    status = "Saved run to " + dir.string();
    status += blenderBackground ? "; rendering frames into render/" : "; Blender started";
  }

  // Called by Polyscope once per drawn frame.
  void ui() {
    ImGui::PushItemWidth(220);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
      if (ImGui::Button("Save")) {
        fft::saveScene(scene, scenePath.string());
        status = "Saved";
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

      ImGui::Separator();
      ImGui::TextUnformatted("Renderer");
      renderUi();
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
