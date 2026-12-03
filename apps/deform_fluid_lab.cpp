// Fruit Fly Town deformable fluid lab: an FEM fruit (corotational or TLED) dropped into the PBF basin,
// shown live in Polyscope. Fluid-structure interaction both ways: the water's pressure and
// collisions push (and squash) the fruit, the fruit displaces the water and splashes.
//
//   fft_deform_fluid [scenes/deform_basin.json]
//
// The fluid scene file gives the time settings, the water material, the basin and the still
// water (its fountain and rigid bodies are not used); the fruit is set up in the panel.
#include "camera_video.hpp"
#include "deform_view.hpp"
#include "step_settings.hpp"
#include "fft/io/FluidSceneIO.hpp"
#include <polyscope/point_cloud.h>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>

namespace fs = std::filesystem;
using fft::Vec3;

namespace {
const fs::path root = FFT_SOURCE_DIR;
const double kSmallestH = .04, kLargestH = .15;  // particle size slider, m (as in fft_fluid)

struct Fruit {
  double radius = .15;
  Vec3 position{0, 0, .9};  // centre at the start
  double speed = 0;         // m/s downwards at the start
  int refinement = 1, shells = 3;
  fft::DeformableMaterial material;
};

void drawBasin(const std::vector<fft::SolidBox>& solids) {
  Eigen::MatrixXd v(8 * solids.size(), 3);
  Eigen::MatrixXi f(12 * solids.size(), 3);
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (size_t k = 0; k < solids.size(); ++k) {
    for (int i = 0; i < 8; ++i) {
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

struct DeformFluidLab {
  fs::path scenePath;
  fft::FluidScene scene;
  Fruit fruit;
  std::unique_ptr<fft::DeformableSimulation> sim;
  deform::BodyView view;
  deform::SolverPanel solver;
  deform::Playback playback;
  deform::History heightHistory, forceHistory;
  bool useGpu = fft::FluidSolver::gpuAvailable();
  bool showBodyParticles = false, showForces = false;
  int colorBy = 0;  // 0 = speed, 1 = density error (as in fft_fluid)
  double startEnergy = 0, msPerStep = 0, restDiameter = 0;
  double particleSize = 0;       // smoothing radius h in m chosen with the slider; 0 = the scene's
  double sampling = 0;           // fruit particles per spacing along a triangle side; 0 = the scene's
  fft_view::StepSettings steps;  // timestep, PBF iterations, viscosity (overrides of the file's)
  double fileTimestep = 0;       // the scene file's values, for the panel
  fft::FluidMaterial fileMaterial;
  fft_view::CameraVideo video;
  fft_view::EscapedWater escaped;  // ground friction (live) and the optional removal of far water
  fft_view::Cohesion cohesion;     // the pull on thin water (live)
  fft::Body fruitForCamera;
  std::string status;

  void reset() {
    scene = fft::loadFluidScene(scenePath.string());
    fileTimestep = scene.timestep, fileMaterial = scene.material;
    steps.apply(scene);
    // Particle size as in fft_fluid: the basin and the water block stay the same, so the
    // particle count grows as 1/h^3 (spacing h/2); epsilon scales as 1/h^2 (the lambda
    // denominator shrinks as h^2). The fruit's own water particles follow the new spacing.
    double sceneH = scene.material.smoothing_radius;
    if (particleSize <= 0) particleSize = sceneH;
    scene.material.smoothing_radius = particleSize;
    scene.tuning.relaxation *= (sceneH / particleSize) * (sceneH / particleSize);
    if (sampling <= 0) sampling = scene.tuning.deformableSampling;
    scene.tuning.deformableSampling = sampling;
    fft::DeformableBody body(fft::TetMesh::sphere(fruit.radius, fruit.refinement, fruit.shells), fruit.material);
    body.translate(fruit.position);
    body.setVelocity({0, 0, -fruit.speed});
    sim = std::make_unique<fft::DeformableSimulation>(body, scene.timestep);
    sim->gravity = scene.gravity;
    sim->groundZ = scene.groundZ;
    sim->addWater(scene, useGpu ? fft::FluidSolver::Device::Gpu : fft::FluidSolver::Device::Cpu);
    escaped.apply(*sim->water);
    cohesion.apply(*sim->water);
    solver.apply(*sim, fruit.material);
    restDiameter = sim->body.extent(2);
    startEnergy = deform::totalEnergy(*sim);
    heightHistory.values.clear();
    forceHistory.values.clear();
    playback.reset();
    playback.fps = scene.fps;
    polyscope::removeAllStructures();
    polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
    polyscope::options::groundPlaneHeight = float(scene.groundZ);
    drawBasin(scene.solids);
    view.reset(*sim);
    drawWater();
    fft_view::fixSceneExtents();  // far-flung particles must not resize the view
    status.clear();
  }

  void drawWater() {
    const fft::FluidSolver& water = *sim->water;
    std::vector<Vec3> points;
    std::vector<double> value;
    for (size_t i = 0; i < water.size(); ++i) {
      if (!water.isActive(i)) continue;
      points.push_back(water.positions()[i]);
      value.push_back(colorBy == 0 ? water.velocities()[i].norm() : water.densities()[i] / scene.material.rest_density - 1);
    }
    auto* cloud = polyscope::registerPointCloud("water", deform::toMatrix(points));
    cloud->setPointRadius(water.particleSpacing() / 2, false);
    auto* q = cloud->addScalarQuantity(colorBy == 0 ? "speed (m/s)" : "density error", value);
    q->setColorMap(colorBy == 0 ? "blues" : "coolwarm");
    if (colorBy == 1) q->setMapRange({-.05, .05});  // blue: 5% too thin, red: 5% too dense
    q->setEnabled(true);
    auto* body = polyscope::registerPointCloud("fruit particles", deform::toMatrix(water.deformableParticles()));
    body->setPointRadius(water.particleSpacing() / 4, false);
    body->setPointColor({.3f, .3f, .3f});
    body->setEnabled(showBodyParticles);
    auto* mesh = polyscope::getSurfaceMesh("fruit");
    auto* forces = mesh->addVertexVectorQuantity("water force (N)", deform::toMatrix(water.deformableVertexForces(0)));
    forces->setEnabled(showForces);
  }

  void advanceFrame() {
    long before = sim->stepCount();
    auto start = std::chrono::steady_clock::now();
    sim->advanceTo(playback.nextTime());
    long taken = sim->stepCount() - before;
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (taken > 0) msPerStep = ms / taken;
    heightHistory.add(sim->body.centreOfMass().z());
    forceHistory.add(sim->water->deformableForce(0).z());
    view.draw(*sim);
    drawWater();
  }

  // The camera's and recorder's view of the lab: the fruit (centre).
  fft_view::LiveSource videoSource() {
    fft_view::LiveSource s;
    s.now = [this] { return sim->time(); };
    s.rate = playback.fps;
    s.advance = [this] { advanceFrame(); };
    s.list = [this] {
      fruitForCamera = deform::cameraBody(sim->body, "fruit");
      return std::vector<const fft::Body*>{&fruitForCamera};
    };
    return s;
  }

  // Free surface away from the fruit: the height below which 98% of that water lies, plus half a
  // spacing. (The highest particle alone read up to ~1 cm high: single particles sit on top.)
  double surfaceHeight() const {
    const fft::FluidSolver& w = *sim->water;
    Vec3 c = sim->body.centreOfMass();
    std::vector<double> heights;
    for (size_t i = 0; i < w.size(); ++i)
      if (w.isActive(i) && (w.positions()[i] - c).head<2>().norm() > fruit.radius * 2) heights.push_back(w.positions()[i].z());
    if (heights.empty()) return -1e9;
    auto k = heights.begin() + long(.98 * double(heights.size() - 1));
    std::nth_element(heights.begin(), k, heights.end());
    return *k + w.particleSpacing() / 2;
  }

  void statistics() {
    const auto& b = sim->body;
    const auto& w = *sim->water;
    double g = -sim->gravity.z(), surface = surfaceHeight();
    double submerged = 0;  // share of the volume below the surface, by tet centroids
    for (size_t t = 0; t < b.mesh().tets.size(); ++t) {
      Vec3 c = Vec3::Zero();
      for (int i = 0; i < 4; ++i) c += b.x[b.mesh().tets[t][i]] / 4;
      if (c.z() < surface) submerged += b.restVolume(t);
    }
    submerged /= b.mesh().volume();
    double fastest = 0;
    for (size_t i = 0; i < w.size(); ++i)
      if (w.isActive(i)) fastest = std::max(fastest, w.velocities()[i].norm());
    ImGui::Text("Time %.2f s   step %ld   %.2f ms per step on the %s", sim->time(), sim->stepCount(), msPerStep,
                useGpu ? "GPU (water)" : "CPU");
    ImGui::Text("Water: %zu particles, surface z %.3f m, fastest %.2f m/s", w.size(), surface, fastest);
    ImGui::Text("Fruit: centre z %.3f m, speed %.2f m/s, %.0f%% under water", b.centreOfMass().z(),
                b.momentum().norm() / b.totalMass(), 100 * submerged);
    ImGui::Text("Water force up %.1f N; weight %.1f N; rho g V (fully under) %.1f N", w.deformableForce(0).z(),
                b.totalMass() * g, scene.material.rest_density * g * b.mesh().volume());
    ImGui::Text("Archimedes: floats %.0f%% under water (density %.0f / %.0f)",
                100 * std::min(1.0, b.material().density / scene.material.rest_density), b.material().density,
                scene.material.rest_density);
    ImGui::Text("Height %.1f%% of the rest diameter, volume %+.2f%%, largest von Mises %.3g Pa",
                100 * b.extent(2) / restDiameter, 100 * (b.volume() / b.mesh().volume() - 1), view.maxStress);
    ImGui::Text("Plastic strain %.3f", b.maxPlasticStrain());
    deform::energyStats(*sim, startEnergy);
    heightHistory.plot("fruit centre z (m)", "height");
    forceHistory.plot("water force up (N)", "force");
  }

  void ui() {
    ImGui::PushItemWidth(170);
    ImGui::TextWrapped("Fluid scene: %s", scenePath.c_str());
    try {
      fft_view::LiveSource source = videoSource();
      bool recording = video.tick(source);  // places the camera; while recording: captures and simulates one frame
      if (recording) playback.playing = false;
      ImGui::SeparatorText("Playback");
      if (recording) {
        ImGui::TextColored({1, .6f, .2f, 1}, "Recording: playback and restarts wait until it ends");
      } else {
        if (ImGui::Button(playback.playing ? "Pause" : "Play")) playback.playing = !playback.playing;
        ImGui::SameLine();
        if (ImGui::Button("Step")) advanceFrame();
        ImGui::SameLine();
        if (ImGui::Button("Reset (drop the fruit)")) reset();
        if (playback.tick()) advanceFrame();
        if (playback.playing && playback.behind)
          ImGui::TextColored({1, .6f, .2f, 1}, "Slower than real time: playing in slow motion");
        ImGui::BeginDisabled(!fft::FluidSolver::gpuAvailable());
        if (ImGui::Checkbox("Water on the GPU (restarts)", &useGpu)) reset();
        ImGui::EndDisabled();
        ImGui::SliderScalar("particle size h (m)", ImGuiDataType_Double, &particleSize, &kSmallestH, &kLargestH, "%.3f");
        if (ImGui::IsItemDeactivatedAfterEdit()) reset();
        ImGui::TextDisabled("Restarts with the same water: smaller h, more particles (x8 per half);");
        ImGui::TextDisabled("smaller h also wants a smaller timestep (particles move further per h).");
      }
      if (ImGui::CollapsingHeader("Timestep (restarts)")) {
        if (recording) ImGui::TextDisabled("(not while recording)");
        else if (steps.ui(fileTimestep, &fileMaterial, playback.fps)) reset();
        ImGui::TextDisabled("The fruit's FEM uses the same dt (TLED: its own substeps inside it).");
      }
      if (ImGui::CollapsingHeader("Camera and video")) video.livePanel(source, root / "runs");

      ImGui::SeparatorText("Solver (live)");
      solver.ui(*sim, fruit.material);
      ImGui::SeparatorText("Material (live)");
      if (deform::materialEditor(fruit.material, solver.tled)) sim->body.setMaterial(fruit.material);
      ImGui::TextDisabled("Density below the water's floats, above it sinks.");

      if (ImGui::CollapsingHeader("Fruit start and mesh (restart)")) {
        bool changed = deform::drag("radius (m)", fruit.radius, .005f, .06, .4, "%.3f");
        changed |= ImGui::DragScalarN("start centre (m)", ImGuiDataType_Double, fruit.position.data(), 3, .01f);
        changed |= deform::drag("start speed down (m/s)", fruit.speed, .05f, 0, 20, "%.2f");
        changed |= ImGui::SliderInt("icosphere refinement", &fruit.refinement, 0, 3);
        changed |= ImGui::SliderInt("tet layers", &fruit.shells, 1, 6);
        if (changed) reset();
      }
      ImGui::SeparatorText("Coupling");
      ImGui::SliderScalar("water -> fruit share", ImGuiDataType_Double, &sim->water->tuning.bodyCoupling, &kZero, &kOne, "%.2f");
      static constexpr double kSparsest = 1, kDensest = 3;
      ImGui::SliderScalar("fruit particle density (restarts)", ImGuiDataType_Double, &sampling, &kSparsest, &kDensest, "%.2f");
      if (ImGui::IsItemDeactivatedAfterEdit()) reset();
      ImGui::TextDisabled("Fruit particles per spacing along each triangle side (now %zu). Use 1.5 for", sim->water->deformableParticles().size());
      ImGui::TextDisabled("h <= 0.07: at 1 water sits in the dips between them, drops stick and the fruit");
      ImGui::TextDisabled("floats too deep. At h = 0.1, 1 (the default) is closer to rho g V.");
      ImGui::SeparatorText("Water cohesion");
      cohesion.ui(*sim->water, scene.timestep);
      ImGui::SeparatorText("Water outside the basin");
      escaped.ui(*sim->water);
      ImGui::SeparatorText("View");
      if (ImGui::RadioButton("Water colour by speed", colorBy == 0)) colorBy = 0, drawWater();
      ImGui::SameLine();
      if (ImGui::RadioButton("by density error", colorBy == 1)) colorBy = 1, drawWater();
      if (colorBy == 1) ImGui::TextDisabled("rho / rho0 - 1: blue -5%% (too thin), white 0, red +5%% (squeezed)");
      view.ui(*sim);
      if (ImGui::Checkbox("Show the fruit's water particles", &showBodyParticles))
        polyscope::getPointCloud("fruit particles")->setEnabled(showBodyParticles);
      if (ImGui::Checkbox("Show the water force on the vertices", &showForces)) drawWater();
      ImGui::SeparatorText("Statistics");
      statistics();
    } catch (const std::exception& e) {
      status = e.what();
      playback.playing = false;
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }

  static constexpr double kZero = 0, kOne = 1;
};
}  // namespace

int main(int argc, char** argv) {
  if (argc > 2) {
    std::cerr << "Usage: fft_deform_fluid [fluid_scene.json]\n";
    return 2;
  }
  try {
    deform::initPolyscope("Fruit Fly Town: deformable fluid lab");
    DeformFluidLab app;
    app.scenePath = fs::absolute(argc == 2 ? fs::path(argv[1]) : root / "scenes" / "deform_basin.json");
    app.fruit.material.density = 700;
    app.fruit.material.youngs_modulus = 1e5;
    app.reset();
    app.video.cameraFile = root / "runs" / "cameras" / "fft_deform_fluid.json";
    app.video.loadCamera();
    std::snprintf(app.video.recorder.name, sizeof app.video.recorder.name, "deform_fluid");
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
