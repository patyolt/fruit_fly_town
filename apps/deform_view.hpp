// Shared Polyscope/ImGui pieces of the deformable labs (fft_deform, fft_deform_fluid):
// drawing the FEM body, the material editor, playback pacing and body statistics.
#pragma once
#include "fft/model/DeformableSimulation.hpp"
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <polyscope/volume_mesh.h>
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace deform {
using fft::Vec3;

inline Eigen::MatrixXd toMatrix(const std::vector<Vec3>& points) {
  Eigen::MatrixXd m(points.size(), 3);
  for (size_t i = 0; i < points.size(); ++i) m.row(i) = points[i].transpose();
  return m;
}

inline bool drag(const char* label, double& v, float speed, double lo, double hi, const char* format = "%.4g") {
  bool changed = ImGui::DragScalar(label, ImGuiDataType_Double, &v, speed, &lo, &hi, format);
  v = std::clamp(v, lo, hi);
  return changed;
}

// Material parameters; returns true when one changed (the caller applies them live).
inline bool materialEditor(fft::DeformableMaterial& m) {
  bool changed = false;
  changed |= drag("Young's modulus E (Pa)", m.youngs_modulus, 1000, 1e3, 1e8, "%.3g");
  changed |= drag("Poisson ratio nu", m.poisson_ratio, .002f, 0, .49, "%.3f");
  changed |= drag("density (kg/m^3)", m.density, 5, 50, 5000, "%.0f");
  changed |= drag("damping beta (s)", m.damping, .0005f, 0, .2, "%.4f");
  changed |= drag("mass damping alpha (1/s)", m.mass_damping, .01f, 0, 20, "%.2f");
  changed |= drag("yield strength (Pa, 0 = elastic)", m.yield_strength, 500, 0, 1e7, "%.3g");
  changed |= drag("hardening H (Pa)", m.hardening, 500, 0, 1e7, "%.3g");
  changed |= drag("friction mu", m.friction, .01f, 0, 2, "%.2f");
  ImGui::TextDisabled("Stiffness-proportional damping C = alpha M + beta K. Yield: von Mises,");
  ImGui::TextDisabled("sigma_vm > yield + H * plastic strain leaves a permanent deformation.");
  return changed;
}

// Tet ids per vertex, to average per-tet values (stress, plastic strain) on the vertices.
inline std::vector<std::vector<int>> tetsOfVertices(const fft::TetMesh& mesh) {
  std::vector<std::vector<int>> tets(mesh.vertices.size());
  for (size_t t = 0; t < mesh.tets.size(); ++t)
    for (int i = 0; i < 4; ++i) tets[mesh.tets[t][i]].push_back(int(t));
  return tets;
}

// The body as a surface mesh (coloured by von Mises stress or plastic strain) and optionally
// its tets (a Polyscope volume mesh, best seen with a slice plane).
struct BodyView {
  int colorBy = 0;  // 0 von Mises stress, 1 equivalent plastic strain, 2 plain
  bool showTets = false;
  std::vector<std::vector<int>> vertexTets;
  double maxStress = 0;

  void reset(const fft::DeformableBody& body) {
    vertexTets = tetsOfVertices(body.mesh());
    Eigen::MatrixXi faces(body.mesh().surface.size(), 3);
    for (size_t f = 0; f < body.mesh().surface.size(); ++f) faces.row(f) = body.mesh().surface[f].transpose();
    auto* mesh = polyscope::registerSurfaceMesh("fruit", toMatrix(body.x), faces);
    mesh->setSurfaceColor({.95f, .55f, .2f});
    mesh->setEdgeWidth(1);
    Eigen::MatrixXi tets(body.mesh().tets.size(), 4);
    for (size_t t = 0; t < body.mesh().tets.size(); ++t) tets.row(t) = body.mesh().tets[t].transpose();
    auto* volume = polyscope::registerTetMesh("fruit tets", toMatrix(body.x), tets);
    volume->setEnabled(showTets);
    draw(body);
  }

  void draw(const fft::DeformableBody& body) {
    auto* mesh = polyscope::getSurfaceMesh("fruit");
    mesh->updateVertexPositions(toMatrix(body.x));
    polyscope::getVolumeMesh("fruit tets")->updateVertexPositions(toMatrix(body.x));
    std::vector<double> stress(body.mesh().tets.size());
    maxStress = 0;
    for (size_t t = 0; t < stress.size(); ++t) maxStress = std::max(maxStress, stress[t] = body.vonMises(t));
    if (colorBy == 2) {
      mesh->removeAllQuantities();
      return;
    }
    std::vector<double> value(body.x.size(), 0);
    for (size_t v = 0; v < value.size(); ++v) {
      for (int t : vertexTets[v]) value[v] += colorBy == 0 ? stress[t] : body.equivalentPlasticStrain[t];
      value[v] /= std::max<size_t>(vertexTets[v].size(), 1);
    }
    auto* q = mesh->addVertexScalarQuantity(colorBy == 0 ? "von Mises stress (Pa)" : "plastic strain", value);
    q->setColorMap(colorBy == 0 ? "viridis" : "reds");
    if (colorBy == 1) q->setMapRange({0, std::max(.05, body.maxPlasticStrain())});
    q->setEnabled(true);
  }

  void ui(const fft::DeformableBody& body) {
    bool changed = ImGui::RadioButton("Colour by von Mises stress", &colorBy, 0);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("plastic strain", &colorBy, 1);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("none", &colorBy, 2);
    if (changed) draw(body);
    if (ImGui::Checkbox("Show tets (use a slice plane)", &showTets))
      polyscope::getVolumeMesh("fruit tets")->setEnabled(showTets);
  }
};

// Real-time pacing as in fft_app / fft_fluid: frame k shows the physics step nearest to k / fps;
// when simulating is slower than real time, playback goes into slow motion (nothing skipped).
struct Playback {
  int fps = 60;
  int frame = 0;
  bool playing = false, behind = false;
  double due = 0;

  void reset() { frame = 0, playing = false, due = 0; }
  // Returns true when the caller should advance one frame now.
  bool tick() {
    if (!playing) return false;
    due += ImGui::GetIO().DeltaTime * fps;
    bool advance = due >= 1;
    if (advance) due -= 1;
    behind = due >= 1;
    if (behind) due = 0;
    return advance;
  }
  double nextTime() { return double(++frame) / fps; }
};

// A short history of one value, shown as a line plot.
struct History {
  std::deque<float> values;
  size_t length = 600;
  void add(double v) {
    values.push_back(float(v));
    if (values.size() > length) values.pop_front();
  }
  void plot(const char* label, const char* overlay) const {
    std::vector<float> v(values.begin(), values.end());
    ImGui::PlotLines(label, v.data(), int(v.size()), 0, overlay, FLT_MAX, FLT_MAX, ImVec2(0, 70));
  }
};

// Energies of the body (J): kinetic, elastic, gravity (zero at z = 0) and their sum.
inline void energyStats(const fft::DeformableBody& b, const Vec3& gravity, double startEnergy) {
  double kinetic = b.kineticEnergy(), elastic = b.elasticEnergy(), potential = b.gravityEnergy(gravity);
  double total = kinetic + elastic + potential;
  ImGui::Text("Energy: kinetic %.2f J, elastic %.2f J, gravity %.2f J", kinetic, elastic, potential);
  ImGui::Text("        total %.2f J, dissipated since the start %.2f J", total, startEnergy - total);
}

inline void initPolyscope(const char* title) {
  polyscope::options::programName = title;
  polyscope::view::upDir = polyscope::UpDir::ZUp;
#if defined(__linux__)
  if (std::getenv("WSL_DISTRO_NAME")) {  // WSLg: NVIDIA via Mesa D3D12, X11 (Wayland path crashes here)
    setenv("GALLIUM_DRIVER", "d3d12", 0);
    setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA", 0);
    glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
  }
#endif
  polyscope::init();
}
}  // namespace deform
