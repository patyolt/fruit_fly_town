// Shared Polyscope/ImGui pieces of the deformable labs (fft_deform, fft_deform_fluid):
// drawing the FEM body, the material editor, the solver choice (corotational implicit FEM or
// TLED), playback pacing and body statistics.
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

// Material parameters; returns true when one changed (the caller applies them live). TLED
// uses E, nu (initial shear and bulk moduli), density, alpha (= alpha_D) and friction; it has
// no stiffness damping and no plasticity, so those fields are disabled then.
inline bool materialEditor(fft::DeformableMaterial& m, bool tled = false) {
  bool changed = false;
  changed |= drag("Young's modulus E (Pa)", m.youngs_modulus, 1000, 1e3, 1e8, "%.3g");
  // nu = 0.5 (incompressible) makes the bulk modulus infinite; 0.499 is as close as the solvers go.
  changed |= drag("Poisson ratio nu", m.poisson_ratio, .001f, 0, .499, "%.3f");
  changed |= drag("density (kg/m^3)", m.density, 5, 50, 5000, "%.0f");
  ImGui::BeginDisabled(tled);
  changed |= drag("damping beta (s)", m.damping, .0005f, 0, .2, "%.4f");
  ImGui::EndDisabled();
  changed |= drag("mass damping alpha (1/s)", m.mass_damping, .01f, 0, 20, "%.2f");
  ImGui::BeginDisabled(tled);
  changed |= drag("yield strength (Pa, 0 = elastic)", m.yield_strength, 500, 0, 1e7, "%.3g");
  changed |= drag("hardening H (Pa)", m.hardening, 500, 0, 1e7, "%.3g");
  ImGui::EndDisabled();
  changed |= drag("friction mu", m.friction, .01f, 0, 2, "%.2f");
  if (tled) {
    ImGui::TextDisabled("TLED: mu and kappa from E and nu; damping D = alpha M (also slows free fall);");
    ImGui::TextDisabled("no stiffness damping, no plasticity (use the Prony term for dissipation).");
  } else {
    ImGui::TextDisabled("Stiffness-proportional damping C = alpha M + beta K. Yield: von Mises,");
    ImGui::TextDisabled("sigma_vm > yield + H * plastic strain leaves a permanent deformation.");
  }
  return changed;
}

// Which FEM solver steps the body: the corotational implicit DeformableSolver or NiftySim's
// TLED (TledSolver) with its hyperelastic models, element types, integrators and the GPU.
struct SolverPanel {
  bool tled = false;
  fft::TledSolver::Options options;
  bool viscous = true;  // one isochoric Prony term
  double viscoAlpha = .3, viscoTau = .02;

  SolverPanel() { options.material.locking_stretch = 2; }

  // Puts the choice into the simulation (TLED refuses plastic materials: the yield strength is
  // switched off then, visibly in the material panel).
  void apply(fft::DeformableSimulation& sim, fft::DeformableMaterial& material) {
    if (!tled) {
      sim.useCorotational();
      return;
    }
    if (material.plastic()) {
      material.yield_strength = 0;
      sim.body.setMaterial(material);
    }
    options.material.isochoric_relaxation.clear();
    if (viscous) options.material.isochoric_relaxation.push_back({viscoAlpha, viscoTau});
    sim.useTled(options);
  }

  template <class E>
  static bool combo(const char* label, E& value, std::initializer_list<const char*> names) {
    int index = int(value);
    bool changed = false;
    if (ImGui::BeginCombo(label, names.begin()[index])) {
      for (int k = 0; k < int(names.size()); ++k)
        if (ImGui::Selectable(names.begin()[k], k == index)) value = E(k), changed = true;
      ImGui::EndCombo();
    }
    return changed;
  }

  void ui(fft::DeformableSimulation& sim, fft::DeformableMaterial& material) {
    using Model = fft::HyperelasticMaterial::Model;
    bool changed = ImGui::RadioButton("Corotational implicit (plasticity)", !tled) && tled;
    if (changed) tled = false;
    ImGui::SameLine();
    if (ImGui::RadioButton("TLED explicit (NiftySim)", tled) && !tled) tled = changed = true;
    if (tled) {
      auto& h = options.material;
      changed |= combo("model", h.model, {"neo-Hookean", "polynomial", "Arruda-Boyce", "transversely isotropic"});
      if (h.model == Model::Polynomial) {
        changed |= drag("C01 (Pa, C10 = mu/2 - C01)", h.c01, 100, 0, material.lameMu() / 2 * .999, "%.4g");
        changed |= drag("C20 (Pa)", h.c20, 100, -1e6, 1e6, "%.4g");
        changed |= drag("C11 (Pa)", h.c11, 100, -1e6, 1e6, "%.4g");
        changed |= drag("C02 (Pa)", h.c02, 100, -1e6, 1e6, "%.4g");
        changed |= drag("D2 (1/Pa, 0 = none)", h.d2, 1e-7f, 0, 1, "%.3g");
      }
      if (h.model == Model::ArrudaBoyce) changed |= drag("locking stretch lambda_m", h.locking_stretch, .01f, 1.05, 20, "%.2f");
      if (h.model == Model::TransverselyIsotropic) {
        changed |= drag("fibre stiffness eta (Pa)", h.fibre_stiffness, 1000, 0, 1e8, "%.3g");
        changed |= ImGui::DragScalarN("fibre direction a0", ImGuiDataType_Double, h.fibre_direction.data(), 3, .01f);
        if (h.fibre_direction.norm() < 1e-6) h.fibre_direction = fft::Vec3::UnitZ();
      }
      changed |= ImGui::Checkbox("visco-hyperelastic (isochoric Prony term)", &viscous);
      if (viscous) {
        changed |= drag("Prony alpha (relaxing share)", viscoAlpha, .005f, .01, .95, "%.2f");
        changed |= drag("Prony tau (s)", viscoTau, .001f, 1e-3, 10, "%.3f");
      }
      changed |= combo("element", options.element, {"linear tet", "nodal-averaged pressure tet"});
      changed |= combo("integrator", options.integrator, {"central difference", "explicit Newmark"});
      ImGui::BeginDisabled(!fft::TledSolver::gpuAvailable());
      bool gpu = options.device == fft::TledSolver::Device::Gpu;
      if (ImGui::Checkbox("element and node loops on the GPU (CUDA, float)", &gpu)) {
        options.device = gpu ? fft::TledSolver::Device::Gpu : fft::TledSolver::Device::Cpu;
        changed = true;
      }
      ImGui::EndDisabled();
      changed |= drag("timestep safety (x critical)", options.timestepSafety, .01f, .05, 1, "%.2f");
    }
    if (changed) apply(sim, material);
    if (sim.usesTled()) {
      double critical = sim.tled->criticalTimestep(sim.body);
      ImGui::TextDisabled("Critical timestep %.3g ms: %d explicit substeps per %.3g ms step", 1e3 * critical,
                          sim.tled->substeps(sim.body, sim.timestep), 1e3 * sim.timestep);
    }
  }
};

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

  void reset(const fft::DeformableSimulation& sim) {
    const fft::DeformableBody& body = sim.body;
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
    draw(sim);
  }

  void draw(const fft::DeformableSimulation& sim) {
    const fft::DeformableBody& body = sim.body;
    auto* mesh = polyscope::getSurfaceMesh("fruit");
    mesh->updateVertexPositions(toMatrix(body.x));
    polyscope::getVolumeMesh("fruit tets")->updateVertexPositions(toMatrix(body.x));
    std::vector<double> stress = sim.vonMises();  // of the active solver's material model
    maxStress = 0;
    for (double s : stress) maxStress = std::max(maxStress, s);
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

  void ui(const fft::DeformableSimulation& sim) {
    bool changed = ImGui::RadioButton("Colour by von Mises stress", &colorBy, 0);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("plastic strain", &colorBy, 1);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("none", &colorBy, 2);
    if (changed) draw(sim);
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

// Energies of the body (J): kinetic, elastic (of the active solver's model), gravity (zero at
// z = 0) and their sum.
inline double totalEnergy(const fft::DeformableSimulation& sim) {
  return sim.body.kineticEnergy() + sim.elasticEnergy() + sim.body.gravityEnergy(sim.gravity);
}
inline void energyStats(const fft::DeformableSimulation& sim, double startEnergy) {
  const fft::DeformableBody& b = sim.body;
  double kinetic = b.kineticEnergy(), elastic = sim.elasticEnergy(), potential = b.gravityEnergy(sim.gravity);
  double total = kinetic + elastic + potential;
  ImGui::Text("Energy: kinetic %.2f J, elastic %.2f J, gravity %.2f J", kinetic, elastic, potential);
  ImGui::Text("        total %.2f J, dissipated since the start %.2f J", total, startEnergy - total);
}

// The deformable body as a sphere-like body for the camera (follow / first person): its centre
// of mass, mean velocity and half its largest extent as the radius. Only for the camera.
inline fft::Body cameraBody(const fft::DeformableBody& b, const std::string& id) {
  fft::Body proxy;
  proxy.id = id;
  proxy.kind = "fruit";
  proxy.position = b.centreOfMass();
  proxy.velocity = b.momentum() / b.totalMass();
  proxy.radius = std::max({b.extent(0), b.extent(1), b.extent(2)}) / 2;
  return proxy;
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
