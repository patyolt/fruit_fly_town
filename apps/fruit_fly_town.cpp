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
Eigen::MatrixXd boxVertices(const fft::Body& b) {
  Eigen::MatrixXd v(8, 3);
  for (int i = 0; i < 8; ++i) {
    Vec3 p((i & 1) ? 1 : -1, (i & 2) ? 1 : -1, (i & 4) ? 1 : -1);
    v.row(i) = (b.position + b.rotation * p.cwiseProduct(b.size) / 2).transpose();
  }
  return v;
}
Eigen::MatrixXi boxFaces() {
  Eigen::MatrixXi f(12, 3);
  f << 0,2,3, 0,3,1, 4,5,7, 4,7,6, 0,1,5, 0,5,4, 2,6,7, 2,7,3, 0,4,6, 0,6,2, 1,3,7, 1,7,5;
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
    if (b.shape == "box") polyscope::getSurfaceMesh(b.id)->updateVertexPositions(boxVertices(b));
    else {
      Eigen::MatrixXd p = b.position.transpose();
      polyscope::getPointCloud(b.id)->updatePointPositions(p);
      polyscope::getPointCloud(b.id)->setPointRadius(b.radius, false);
    }
  }
}

// ---------- small ImGui helpers for doubles ----------
bool dragD(const char* l, double& v, float speed = .01f, double lo = 0, double hi = 0) {
  return ImGui::DragScalar(l, ImGuiDataType_Double, &v, speed, lo < hi ? &lo : nullptr, lo < hi ? &hi : nullptr, "%.4g");
}
bool drag3(const char* l, Vec3& v, float speed = .01f) {
  return ImGui::DragScalarN(l, ImGuiDataType_Double, v.data(), 3, speed, nullptr, nullptr, "%.3f");
}
bool combo(const char* l, std::string& value, std::initializer_list<const char*> items) {
  bool changed = false;
  if (ImGui::BeginCombo(l, value.c_str())) {
    for (const char* item : items)
      if (ImGui::Selectable(item, value == item)) { value = item; changed = true; }
    ImGui::EndCombo();
  }
  return changed;
}
bool inputText(const char* l, std::string& s) {
  char buf[128];
  std::snprintf(buf, sizeof buf, "%s", s.c_str());
  if (!ImGui::InputText(l, buf, sizeof buf, ImGuiInputTextFlags_EnterReturnsTrue)) return false;
  s = buf;
  return true;
}

// Euler XYZ in degrees (Blender convention: R = Rz * Ry * Rx).
Vec3 toEuler(const Eigen::Quaterniond& q) {
  Vec3 zyx = q.toRotationMatrix().eulerAngles(2, 1, 0);
  return Vec3(zyx.z(), zyx.y(), zyx.x()) * 180 / M_PI;
}
Eigen::Quaterniond fromEuler(const Vec3& d) {
  Vec3 r = d * M_PI / 180;
  return Eigen::AngleAxisd(r.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(r.y(), Vec3::UnitY()) * Eigen::AngleAxisd(r.x(), Vec3::UnitX());
}

template <class Taken> std::string uniqueName(const std::string& base, Taken taken) {
  for (int n = 1;; ++n)
    if (std::string name = base + "-" + std::to_string(n); !taken(name)) return name;
}

std::string quote(const fs::path& p) { return "'" + p.string() + "'"; }
fs::path blenderBinary() {
  if (const char* e = std::getenv("BLENDER_BIN")) return e;
  if (const char* home = std::getenv("HOME"); home && fs::exists(fs::path(home) / ".local/bin/blender")) return fs::path(home) / ".local/bin/blender";
  return "blender";
}

// ---------- application state ----------
struct App {
  fs::path scenePath;
  fft::Scene scene;                // the edited initial state
  std::vector<Vec3> euler;         // per-body rotation shown in the editor (degrees)
  std::optional<fft::Simulation> sim;
  nlohmann::json recorded;         // frames played in Polyscope, saved as a run at the last frame
  int frame = 1, renderer = 0;
  bool playing = false, blenderBackground = false;
  std::string module = "all";  // debug: run one physics engine at a time
  std::string status;

  void load() {
    scene = fft::loadScene(scenePath.string());
    euler.clear();
    for (const auto& b : scene.bodies) euler.push_back(toEuler(b.rotation));
    resetPlayback();
  }
  void resetPlayback() { sim.reset(); playing = false; frame = 1; rebuild(scene); }
  void startSim() {
    sim.emplace(scene, module);
    recorded = nlohmann::json::array({fft::snapshot(sim->world, 1)});
  }

  void addBody(const std::string& kind, const std::string& shape) {
    fft::Body b;
    b.kind = kind; b.shape = shape;
    b.id = uniqueName(kind, [&](const std::string& n) {
      for (const auto& o : scene.bodies) if (o.id == n) return true;
      return false;
    });
    b.position = {0, 0, 1};
    if (kind == "fly") { b.radius = .08; b.mass = .03; }
    if (kind == "fruit") { b.radius = .3; b.mass = .5; }
    if (shape == "box") b.size = {1.8, .3, .15};
    scene.bodies.push_back(b);
    euler.push_back(Vec3::Zero());
  }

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

  void bodiesUi(bool& changed) {
    if (ImGui::Button("+ Box")) { addBody("rigid", "box"); changed = true; }
    ImGui::SameLine(); if (ImGui::Button("+ Sphere")) { addBody("rigid", "sphere"); changed = true; }
    ImGui::SameLine(); if (ImGui::Button("+ Fruit")) { addBody("fruit", "sphere"); changed = true; }
    ImGui::SameLine(); if (ImGui::Button("+ Fly")) { addBody("fly", "sphere"); changed = true; }
    for (size_t i = 0; i < scene.bodies.size(); ++i) {
      auto& b = scene.bodies[i];
      ImGui::PushID(int(i));
      if (ImGui::TreeNode("body", "%s  (%s, %s)", b.id.c_str(), b.kind.c_str(), b.shape.c_str())) {
        std::string id = b.id;
        if (inputText("ID (Enter)", id) && !id.empty()) { b.id = id; changed = true; }
        changed |= combo("Kind", b.kind, {"rigid", "fruit", "fly"});
        changed |= combo("Shape", b.shape, {"box", "sphere"});
        if (ImGui::BeginCombo("Material", b.material.empty() ? "(none)" : b.material.c_str())) {
          if (ImGui::Selectable("(none)", b.material.empty())) { b.material.clear(); changed = true; }
          for (const auto& [name, m] : scene.materials)
            if (ImGui::Selectable(name.c_str(), b.material == name)) { b.material = name; changed = true; }
          ImGui::EndCombo();
        }
        changed |= ImGui::Checkbox("Fixed", &b.fixed);
        changed |= drag3("Position", b.position);
        if (drag3("Rotation (deg)", euler[i], .5f)) { b.rotation = fromEuler(euler[i]); changed = true; }
        if (b.shape == "box") changed |= drag3("Size", b.size);
        else changed |= dragD("Radius", b.radius, .005f, 1e-4, 100);
        changed |= dragD("Mass (kg)", b.mass, .01f, 1e-6, 1e6);
        if (b.material.empty() || !std::holds_alternative<fft::RigidMaterial>(scene.materials.at(b.material))) {
          changed |= dragD("Friction", b.friction, .01f, 0, 10);
          changed |= dragD("Restitution", b.restitution, .01f, 0, 1);
        }
        changed |= drag3("Velocity", b.velocity);
        changed |= drag3("Angular velocity", b.angular_velocity);
        if (ImGui::Button("Delete")) {
          scene.bodies.erase(scene.bodies.begin() + i);
          euler.erase(euler.begin() + i);
          changed = true;
          ImGui::TreePop(); ImGui::PopID();
          break;
        }
        ImGui::TreePop();
      }
      ImGui::PopID();
    }
  }

  void materialsUi(bool& changed) {
    auto add = [&](const char* base, fft::Material m) {
      scene.materials[uniqueName(base, [&](const std::string& n) { return scene.materials.contains(n); })] = m;
      changed = true;
    };
    if (ImGui::Button("+ Solid")) add("solid", fft::RigidMaterial{});
    ImGui::SameLine(); if (ImGui::Button("+ Fluid")) add("fluid", fft::FluidMaterial{});
    ImGui::SameLine(); if (ImGui::Button("+ Deformable")) add("deformable", fft::DeformableMaterial{});
    for (auto it = scene.materials.begin(); it != scene.materials.end();) {
      auto& [name, m] = *it;
      bool remove = false;
      ImGui::PushID(name.c_str());
      const char* type = std::holds_alternative<fft::RigidMaterial>(m) ? "solid" : std::holds_alternative<fft::FluidMaterial>(m) ? "fluid" : "deformable";
      if (ImGui::TreeNode("material", "%s  (%s)", name.c_str(), type)) {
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
        remove = ImGui::Button("Delete");
        ImGui::TreePop();
      }
      ImGui::PopID();
      if (remove) {
        for (auto& b : scene.bodies) if (b.material == name) b.material.clear();
        it = scene.materials.erase(it);
        changed = true;
      } else {
        ++it;
      }
    }
  }

  void renderUi() {
    ImGui::RadioButton("Polyscope (debug)", &renderer, 0);
    ImGui::SameLine(); ImGui::RadioButton("Blender (RTX)", &renderer, 1);
    if (combo("Module", module, {"all", "rigid", "fly", "fruit", "fluid", "deformable"})) resetPlayback();
    if (renderer == 0) {
      if (ImGui::Button(playing ? "Pause" : "Play")) {
        if (!sim) startSim();
        playing = !playing;
      }
      ImGui::SameLine(); bool step = ImGui::Button("Step");
      ImGui::SameLine(); if (ImGui::Button("Reset")) resetPlayback();
      if ((playing || step) && frame < scene.frames) {
        if (!sim) startSim();
        sim->advance(1.0 / scene.fps);
        ++frame;
        recorded.push_back(fft::snapshot(sim->world, frame));
        update(sim->world);
        if (frame == scene.frames)
          status = "Saved run to " + fft::saveRun(scene, fft::animationJson(scene, module, recorded), runs.string());
      }
      if (frame >= scene.frames) playing = false;
      ImGui::Text("Frame %d / %d (saved as a run at the last frame)", frame, scene.frames);
    } else {
      ImGui::Checkbox("Render in background (no Blender window)", &blenderBackground);
      if (ImGui::Button("Simulate and open in Blender")) runBlender();
    }
  }

  // Simulates into a new run folder and opens it in Blender. The scene file is not touched.
  void runBlender() {
    fs::path dir = fft::saveRun(scene, fft::simulate(scene, module), runs.string());
    std::string cmd = "WAYLAND_DISPLAY= " + quote(blenderBinary());
    cmd += blenderBackground ? " --background" : " --gpu-backend opengl";
    cmd += " --python-exit-code 1 --python " + quote(root / "scripts" / "blender_import.py");
    cmd += " -- " + quote(dir / "scene.json") + " " + quote(dir / "animation.json");
    if (blenderBackground) cmd += " --render " + quote(dir / "render");
    cmd += " > " + quote(dir / "blender.log") + " 2>&1 &";
    if (std::system(cmd.c_str()) != 0) throw std::runtime_error("Could not start Blender");
    status = "Saved run to " + dir.string() + (blenderBackground ? "; rendering frames into render/" : "; Blender started");
  }

  void ui() {
    ImGui::PushItemWidth(220);
    ImGui::TextWrapped("Scene: %s", scenePath.c_str());
    try {
      if (ImGui::Button("Save")) { fft::saveScene(scene, scenePath.string()); status = "Saved"; }
      ImGui::SameLine(); if (ImGui::Button("Reload")) { load(); status = "Reloaded"; }
      bool changed = false;
      if (ImGui::CollapsingHeader("Settings")) settingsUi(changed);
      if (ImGui::CollapsingHeader("Materials")) materialsUi(changed);
      if (ImGui::CollapsingHeader("Bodies", ImGuiTreeNodeFlags_DefaultOpen)) bodiesUi(changed);
      if (changed) { resetPlayback(); status.clear(); }
      ImGui::Separator();
      ImGui::TextUnformatted("Renderer");
      renderUi();
    } catch (const std::exception& e) {
      status = e.what(); playing = false;
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) { std::cerr << "Usage: fft_app [scene.json]\n"; return 2; }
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
