// The labs' time-stepping settings (fft_fluid, fft_deform, fft_deform_fluid): the timestep and,
// with water, the two PBF parameters that depend on it. Each is an override of the scene's own
// value (0 or negative: keep the scene's = the default), applied when the lab restarts. Only settings, no
// physics. See README.md, "Timestep in the labs".
#pragma once
#include "fft/model/FluidScene.hpp"
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <string>

namespace fft_view {
struct StepSettings {
  int stepsPerSecond = 0;  // 1 / timestep
  int iterations = 0;      // PBF constraint iterations per step
  double viscosity = -1;   // XSPH c, applied once per step

  // The scene file's values with the overrides, also in the scene's JSON copy (`source`), so a
  // run saved from it (fft_fluid_render) stores the values it was simulated with.
  void apply(fft::FluidScene& s) const {
    if (stepsPerSecond > 0) s.timestep = 1.0 / stepsPerSecond, s.source["settings"]["timestep"] = s.timestep;
    if (iterations > 0) s.material.iterations = iterations, s.source["material"]["iterations"] = iterations;
    if (viscosity >= 0) s.material.viscosity = viscosity, s.source["material"]["viscosity"] = viscosity;
  }
  double timestep(double sceneTimestep) const { return stepsPerSecond > 0 ? 1.0 / stepsPerSecond : sceneTimestep; }

  // The panel. `file`: the scene file's values (material: null without water, then the PBF
  // parameters are not shown); fps: display frames per second (the timestep stays a whole
  // fraction of a frame). Returns true when a value changed (the caller restarts).
  bool ui(double fileTimestep, const fft::FluidMaterial* file, int fps) {
    bool changed = false;
    int fileSteps = int(std::lround(1 / fileTimestep));
    int shown = stepsPerSecond > 0 ? stepsPerSecond : fileSteps;
    // Any multiple of the fps (so every display frame is a whole number of steps): type a value
    // and press Enter, or step by one fps with -/+.
    int n = shown;
    bool entered = ImGui::InputInt("steps per second", &n, fps, 10 * fps, ImGuiInputTextFlags_EnterReturnsTrue);
    if (entered || ImGui::IsItemDeactivatedAfterEdit()) {
      n = std::clamp(int(std::lround(double(n) / fps)) * fps, fps, 4000 / fps * fps);
      if (n != shown) stepsPerSecond = n == fileSteps ? 0 : n, changed = true;
    }
    ImGui::TextDisabled("dt %.3f ms, %d steps per frame (%d fps)%s", 1e3 / shown, shown / fps, fps,
                        shown == fileSteps ? ", the default" : "");
    if (file) {
      int it = iterations > 0 ? iterations : file->iterations;
      if (ImGui::SliderInt("PBF iterations per step", &it, 1, 16)) iterations = it == file->iterations ? 0 : it;
      changed |= ImGui::IsItemDeactivatedAfterEdit();
      double c = viscosity >= 0 ? viscosity : file->viscosity;
      static constexpr double kNone = 0, kMost = .5;
      if (ImGui::SliderScalar("XSPH viscosity c (per step)", ImGuiDataType_Double, &c, &kNone, &kMost, "%.3f"))
        viscosity = c == file->viscosity ? -1 : c;
      changed |= ImGui::IsItemDeactivatedAfterEdit();
      int perSecond = shown * it, filePerSecond = fileSteps * file->iterations;
      ImGui::Text("Constraint iterations per second: %d (default %d)", perSecond, filePerSecond);
      // Measured in fountain.json, float.json and deform_basin.json (README, "Timestep in the labs").
      if (shown > 960 || perSecond > 2000)
        ImGui::TextColored({1, .6f, .2f, 1}, "Sticky water: PBF gets stiffer with smaller dt, so water hangs over small gaps (the\n"
                                             "fountain's drain) and heavy bodies hover. Lower the iterations (960/s: 1-2).");
      else if (perSecond < 480)
        ImGui::TextColored({1, .6f, .2f, 1}, "Few iterations per second: the water compresses (~10%% at 240/s). Raise them.");
      ImGui::TextDisabled("Larger dt: water squeezes more per step, so it needs more iterations;");
      ImGui::TextDisabled("c is applied once per step, so for about the same damping per second scale");
      ImGui::TextDisabled("it with dt: c' = 1 - (1 - c)^(dt'/dt). A fountain releases at most one disc");
      ImGui::TextDisabled("per step: dt above spacing / jet speed (0.02 s at h = 0.1 m) weakens the jet.");
      ImGui::TextDisabled("Details: README, \"Timestep in the labs\".");
    }
    if ((stepsPerSecond > 0 || iterations > 0 || viscosity >= 0) && ImGui::Button("Back to the defaults")) {
      *this = StepSettings{};
      changed = true;
    }
    return changed;
  }
};

// Water outside the basin (fft_fluid, fft_deform_fluid): the ground's friction for water (live)
// and the optional removal of water that got too far from the basin. `removal`: the lab's choice
// that survives restarts (< -1: the scene's setting, -1: off, >= 0: metres outside the basin).
struct EscapedWater {
  double removal = -2;
  double distance = .5;  // m, shown while removal is on

  void apply(fft::FluidSolver& solver) const {
    if (removal > -2) solver.removeWaterBeyond(removal);
  }
  void ui(fft::FluidSolver& solver) {
    static constexpr double kNone = 0, kMost = 2;
    ImGui::SliderScalar("ground friction mu (water)", ImGuiDataType_Double, &solver.tuning.groundFriction, &kNone, &kMost, "%.2f");
    ImGui::TextDisabled("Only water that left the basin touches the ground; mu 0: it slides forever.");
    bool on = solver.removalDistance() >= 0;
    if (on) distance = solver.removalDistance();
    if (ImGui::Checkbox("Remove water that gets far from the basin", &on)) removal = on ? distance : -1, apply(solver);
    if (on) {
      if (ImGui::DragScalar("farther than (m, sideways)", ImGuiDataType_Double, &distance, .01f, &kNone, nullptr, "%.2f"))
        removal = std::max(distance, 0.0), apply(solver);
      ImGui::TextDisabled("Measured from the basin's outline; removed water is parked like drained");
      ImGui::TextDisabled("water (a running fountain pumps it back). Off by default.");
    }
  }
};
}  // namespace fft_view
