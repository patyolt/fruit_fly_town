// Fruit Fly Town deformable lab: a corotational FEM ball and a rigid ground plane, shown
// live in Polyscope. Drop it to see impact, bounce and elastic recovery; drop a heavy rigid
// weight on it to see sustained compression, lift the weight to see the recovery; give the
// material a yield strength to see permanent (plastic) deformation.
//
//   fft_deform
//
// The scene is set up here in C++; every parameter is in the panel.
#include "deform_view.hpp"
#include <polyscope/surface_mesh.h>
#include <chrono>
#include <iostream>
#include <memory>

using fft::Vec3;

namespace {
struct Setup {
  double radius = .15, dropHeight = .5;  // m, height of the lowest point above the ground
  int refinement = 1, shells = 3;        // mesh: icosphere subdivisions, tet layers
  double timestep = 1.0 / 240;
  fft::DeformableMaterial material;
  // The weight: a rigid box dropped onto the ball
  double weightMass = 40, weightSide = .5, weightThickness = .08, weightGap = .05;
  bool guided = true;  // slides on a vertical guide (a press platen)
};

const int kTimestepChoices[] = {120, 240, 480, 960};

void drawWeight(const fft::Body* weight) {
  if (!weight) {
    if (polyscope::hasSurfaceMesh("weight")) polyscope::removeSurfaceMesh("weight");
    return;
  }
  Eigen::MatrixXd v(8, 3);
  Eigen::Matrix3d R = weight->rotation.toRotationMatrix();
  for (int i = 0; i < 8; ++i) {
    Vec3 corner((i & 1 ? .5 : -.5) * weight->size.x(), (i & 2 ? .5 : -.5) * weight->size.y(),
                (i & 4 ? .5 : -.5) * weight->size.z());
    v.row(i) = (weight->position + R * corner).transpose();
  }
  Eigen::MatrixXi f(12, 3);
  const int quads[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
  for (int q = 0; q < 6; ++q) {
    f.row(2 * q) << quads[q][0], quads[q][1], quads[q][2];
    f.row(2 * q + 1) << quads[q][0], quads[q][2], quads[q][3];
  }
  auto* mesh = polyscope::registerSurfaceMesh("weight", v, f);
  mesh->setSurfaceColor({.45f, .47f, .52f});
}

struct DeformLab {
  Setup setup;
  std::unique_ptr<fft::DeformableSimulation> sim;
  deform::BodyView view;
  deform::Playback playback;
  deform::History heightHistory, energyHistory;
  double restDiameter = 0, startEnergy = 0, msPerStep = 0;
  double lowestHeight = 1e9;  // smallest vertical extent seen (largest compression)
  std::string status;

  fft::DeformableBody makeBody() const {
    fft::DeformableBody body(fft::TetMesh::sphere(setup.radius, setup.refinement, setup.shells), setup.material);
    body.translate({0, 0, setup.radius + setup.dropHeight});
    return body;
  }

  void reset() {
    sim = std::make_unique<fft::DeformableSimulation>(makeBody(), setup.timestep);
    restDiameter = sim->body.extent(2);
    startEnergy = sim->body.kineticEnergy() + sim->body.elasticEnergy() + sim->body.gravityEnergy(sim->gravity);
    lowestHeight = 1e9;
    heightHistory.values.clear();
    energyHistory.values.clear();
    playback.reset();
    polyscope::removeAllStructures();
    polyscope::options::groundPlaneHeightMode = polyscope::GroundPlaneHeightMode::Manual;
    polyscope::options::groundPlaneHeight = float(sim->groundZ);
    view.reset(sim->body);
    status.clear();
  }

  fft::Body* weight() { return sim->rigid.bodies.empty() ? nullptr : &sim->rigid.bodies[0]; }

  void dropWeight() {
    fft::Body plate;
    plate.id = "weight";
    plate.shape = "box";
    plate.size = {setup.weightSide, setup.weightSide, setup.weightThickness};
    plate.mass = setup.weightMass;
    plate.restitution = 0;
    Vec3 top = sim->body.centreOfMass();
    top.z() = sim->body.maxCoordinate(2);
    plate.position = top + Vec3(0, 0, setup.weightThickness / 2 + setup.weightGap);
    sim->rigid.bodies = {plate};
    sim->guideRigidBodies = setup.guided;
    drawWeight(weight());
  }

  void advanceFrame() {
    long before = sim->stepCount();
    auto start = std::chrono::steady_clock::now();
    sim->advanceTo(playback.nextTime());
    long taken = sim->stepCount() - before;
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (taken > 0) msPerStep = ms / taken;
    const auto& b = sim->body;
    lowestHeight = std::min(lowestHeight, b.extent(2));
    heightHistory.add(b.extent(2) / restDiameter);
    energyHistory.add(b.kineticEnergy() + b.elasticEnergy() + b.gravityEnergy(sim->gravity));
    view.draw(b);
    drawWeight(weight());
  }

  void setupUi() {
    if (!ImGui::CollapsingHeader("Ball and mesh (restart)")) return;
    bool changed = deform::drag("radius (m)", setup.radius, .005f, .03, 1, "%.3f");
    changed |= deform::drag("drop height (m)", setup.dropHeight, .01f, 0, 5, "%.2f");
    changed |= ImGui::SliderInt("icosphere refinement", &setup.refinement, 0, 3);
    changed |= ImGui::SliderInt("tet layers", &setup.shells, 1, 6);
    int perSecond = int(std::lround(1 / setup.timestep));
    if (ImGui::BeginCombo("steps per second", std::to_string(perSecond).c_str())) {
      for (int choice : kTimestepChoices)
        if (ImGui::Selectable(std::to_string(choice).c_str(), choice == perSecond)) setup.timestep = 1.0 / choice, changed = true;
      ImGui::EndCombo();
    }
    if (changed) reset();
    ImGui::TextDisabled("%zu vertices, %zu tets", sim->body.x.size(), sim->body.mesh().tets.size());
    ImGui::TextDisabled("Backward Euler damps the bounce; more steps per second keep more of it.");
  }

  void weightUi() {
    ImGui::SeparatorText("Heavy weight");
    deform::drag("weight mass (kg)", setup.weightMass, .5f, .1, 1000, "%.1f");
    deform::drag("weight side (m)", setup.weightSide, .01f, .05, 2, "%.2f");
    deform::drag("weight thickness (m)", setup.weightThickness, .005f, .01, .5, "%.3f");
    if (ImGui::Checkbox("weight on a vertical guide (press)", &setup.guided)) sim->guideRigidBodies = setup.guided;
    ImGui::TextDisabled("Without the guide the weight rolls off the ball, like a balance board.");
    if (ImGui::Button("Drop weight on the ball")) dropWeight();
    ImGui::SameLine();
    ImGui::BeginDisabled(!weight());
    if (ImGui::Button("Lift weight off")) {
      sim->rigid.bodies.clear();
      drawWeight(nullptr);
    }
    ImGui::EndDisabled();
  }

  void statistics() {
    const auto& b = sim->body;
    ImGui::Text("Time %.2f s   step %ld   %.2f ms per step", sim->time(), sim->stepCount(), msPerStep);
    ImGui::Text("Ball: centre z %.3f m, speed %.2f m/s, mass %.2f kg", b.centreOfMass().z(),
                b.momentum().norm() / b.totalMass(), b.totalMass());
    ImGui::Text("Height %.1f%% of the rest diameter (lowest so far %.1f%%), width %.1f%%", 100 * b.extent(2) / restDiameter,
                100 * lowestHeight / restDiameter, 100 * b.extent(0) / restDiameter);
    ImGui::Text("Volume %+.2f%%, largest von Mises stress %.3g Pa, plastic strain %.3f",
                100 * (b.volume() / b.mesh().volume() - 1), view.maxStress, b.maxPlasticStrain());
    ImGui::Text("Contact force: ground %.1f N, weight %.1f N (ball weight %.1f N)", sim->staticContactForce.z(),
                -sim->rigidContactForce.z(), b.totalMass() * -sim->gravity.z());
    if (const fft::Body* w = weight())
      ImGui::Text("Weight: z %.3f m, %.1f kg = %.1f N", w->position.z(), w->mass, w->mass * -sim->gravity.z());
    deform::energyStats(b, sim->gravity, startEnergy);
    heightHistory.plot("height / diameter", "height");
    energyHistory.plot("total energy (J)", "energy");
  }

  void ui() {
    ImGui::PushItemWidth(170);
    try {
      ImGui::SeparatorText("Playback");
      if (ImGui::Button(playback.playing ? "Pause" : "Play")) playback.playing = !playback.playing;
      ImGui::SameLine();
      if (ImGui::Button("Step")) advanceFrame();
      ImGui::SameLine();
      if (ImGui::Button("Reset (drop the ball)")) reset();
      if (playback.tick()) advanceFrame();
      if (playback.playing && playback.behind)
        ImGui::TextColored({1, .6f, .2f, 1}, "Slower than real time: playing in slow motion");

      ImGui::SeparatorText("Material (live)");
      if (deform::materialEditor(setup.material)) sim->body.setMaterial(setup.material);
      if (ImGui::Button("Forget plastic deformation")) sim->body.resetPlasticity();
      setupUi();
      weightUi();
      ImGui::SeparatorText("View");
      view.ui(sim->body);
      ImGui::SeparatorText("Statistics");
      statistics();
    } catch (const std::exception& e) {
      status = e.what();
      playback.playing = false;
    }
    if (!status.empty()) ImGui::TextWrapped("%s", status.c_str());
    ImGui::PopItemWidth();
  }
};
}  // namespace

int main(int argc, char**) {
  if (argc > 1) {
    std::cerr << "Usage: fft_deform\n";
    return 2;
  }
  try {
    deform::initPolyscope("Fruit Fly Town: deformable lab");
    DeformLab app;
    app.setup.material.youngs_modulus = 2e5;
    app.reset();
    polyscope::state::userCallback = [&] { app.ui(); };
    polyscope::show();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
