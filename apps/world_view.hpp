// Drawing what moves besides the rigid bodies in an fft_app scene: the water (particles coloured
// by speed or density error), the water's wall and body particles (how the coupling is
// represented), and the soft fruits' meshes. Used by the live view (fruit_fly_town.cpp) and the
// replay (replay_view.hpp); the static scene (bodies, basin) is scene_view.hpp. Only drawing.
#pragma once
#include "fft/io/WaterFrames.hpp"
#include "fft/model/Simulation.hpp"
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <string>
#include <vector>

namespace fft_view {
struct WorldView {
  int colorBy = 0;  // 0 = speed, 1 = density error
  bool showWater = true, showWalls = false, showBodyParticles = false;
  double spacing = .05;          // particle spacing of the water drawn (radius = spacing / 2)
  fft::WaterFrame lastWater;     // what is drawn now (for the statistics)

  static Eigen::MatrixXd matrix(const std::vector<float>& xyz) {
    Eigen::MatrixXd m(xyz.size() / 3, 3);
    for (size_t i = 0; i < xyz.size() / 3; ++i) m.row(long(i)) << xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2];
    return m;
  }
  static Eigen::MatrixXd matrix(const std::vector<fft::Vec3>& points) {
    Eigen::MatrixXd m(points.size(), 3);
    for (size_t i = 0; i < points.size(); ++i) m.row(long(i)) = points[i].transpose();
    return m;
  }

  // The water of one frame. The block preview of the edited scene is hidden from then on.
  void drawWater(const fft::WaterFrame& f) {
    lastWater = f;
    if (polyscope::hasSurfaceMesh("water (start)")) polyscope::getSurfaceMesh("water (start)")->setEnabled(false);
    auto* cloud = polyscope::registerPointCloud("water", matrix(f.xyz));
    cloud->setPointRadius(spacing / 2, false);
    cloud->setEnabled(showWater);
    std::vector<double> value(f.size());
    for (size_t i = 0; i < f.size(); ++i) value[i] = colorBy == 0 ? f.speedOf(i) : f.densityErrorOf(i);
    auto* q = cloud->addScalarQuantity(colorBy == 0 ? "speed (m/s)" : "density error", value);
    q->setColorMap(colorBy == 0 ? "blues" : "coolwarm");
    if (colorBy == 1) q->setMapRange({-.05, .05});  // blue: 5% too thin, red: 5% too dense
    q->setEnabled(true);
  }

  // Live: the basin's wall particles (fixed) and the bodies' surface particles in the water.
  void drawCoupling(const fft::FluidSolver& solver) {
    auto* walls = polyscope::registerPointCloud("water: wall particles", matrix(solver.boundaryParticles()));
    walls->setPointRadius(spacing / 2, false);
    walls->setPointColor({.4f, .4f, .4f});
    walls->setEnabled(showWalls);
    std::vector<fft::Vec3> body = solver.bodyParticles(), soft = solver.deformableParticles();
    body.insert(body.end(), soft.begin(), soft.end());
    auto* bodies = polyscope::registerPointCloud("water: body particles", matrix(body));
    bodies->setPointRadius(spacing / 4, false);
    bodies->setPointColor({.2f, .2f, .2f});
    bodies->setEnabled(showBodyParticles);
  }

  // A soft fruit's mesh (surface triangles of its tet mesh) at the given vertex positions.
  static void drawSoft(const std::string& id, const std::vector<Eigen::Vector3i>& surface, const Eigen::MatrixXd& vertices,
                       bool visible) {
    std::string name = id + " (soft)";
    if (!polyscope::hasSurfaceMesh(name)) {
      Eigen::MatrixXi f(surface.size(), 3);
      for (size_t t = 0; t < surface.size(); ++t) f.row(long(t)) = surface[t].transpose();
      auto* mesh = polyscope::registerSurfaceMesh(name, vertices, f);
      mesh->setSurfaceColor({.75f, .2f, .45f});
      mesh->setSmoothShade(true);
    } else {
      polyscope::getSurfaceMesh(name)->updateVertexPositions(vertices);
    }
    polyscope::getSurfaceMesh(name)->setEnabled(visible);
  }

  // Everything of a running simulation.
  void drawLive(const fft::Simulation& sim) {
    if (sim.soft)
      for (const auto& f : sim.soft->fruits) drawSoft(sim.world.bodies[f.body].id, f.mesh.mesh().surface, matrix(f.mesh.x), true);
    for (const auto& b : sim.world.bodies)  // eaten soft fruit: no mesh any more
      if (b.soft && b.removed && polyscope::hasSurfaceMesh(b.id + " (soft)")) polyscope::getSurfaceMesh(b.id + " (soft)")->setEnabled(false);
    if (!sim.water) return;
    spacing = sim.water->solver->particleSpacing();
    drawWater(fft::captureWater(*sim.water->solver));
    if (showWalls || showBodyParticles) drawCoupling(*sim.water->solver);
  }

  // View options and the water's statistics (density error of what is drawn).
  void panel(const fft::Simulation* sim) {
    bool redraw = false;
    redraw |= ImGui::RadioButton("Water colour by speed", colorBy == 0) && (colorBy = 0, true);
    ImGui::SameLine();
    redraw |= ImGui::RadioButton("by density error", colorBy == 1) && (colorBy = 1, true);
    if (colorBy == 1) ImGui::TextDisabled("rho / rho0 - 1: blue -5%% (too thin), white 0, red +5%% (squeezed)");
    redraw |= ImGui::Checkbox("Show water", &showWater);
    ImGui::SameLine();
    redraw |= ImGui::Checkbox("wall particles", &showWalls);
    ImGui::SameLine();
    redraw |= ImGui::Checkbox("body particles", &showBodyParticles);
    ImGui::TextDisabled("Body particles: how rigid bodies near the water and soft fruit take part in it.");
    if (redraw && lastWater.size() > 0) drawWater(lastWater);
    if (redraw && sim && sim->water) drawCoupling(*sim->water->solver);
    if (redraw && !sim) {
      if (polyscope::hasPointCloud("water: wall particles")) polyscope::getPointCloud("water: wall particles")->setEnabled(showWalls);
      if (polyscope::hasPointCloud("water: body particles")) polyscope::getPointCloud("water: body particles")->setEnabled(showBodyParticles);
    }
    if (lastWater.size() > 0) {
      double sum = 0, worst = 0;
      for (size_t i = 0; i < lastWater.size(); ++i) sum += lastWater.densityErrorOf(i), worst = std::max(worst, double(std::abs(lastWater.densityErrorOf(i))));
      ImGui::Text("Water: %zu particles shown, density error mean %+.2f%%, worst %.1f%%", lastWater.size(),
                  100 * sum / double(lastWater.size()), 100 * worst);
    }
  }
};
}  // namespace fft_view
