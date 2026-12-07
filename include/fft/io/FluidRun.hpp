#pragma once
#include "fft/io/WaterFrames.hpp"
#include "fft/model/FluidSimulation.hpp"
#include "fft/render/FluidSurface.hpp"
#include <functional>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
namespace fft {

// One recorded frame of a fluid run.
struct FluidFrame {
  int frame = 1;                 // 1 = start state
  double time = 0;               // simulated time, s
  std::vector<float> particles;  // x, y, z of every particle in the pool and the jet (not the drain)
  std::vector<Body> bodies;      // each body's state
  std::vector<Vec3> bodyForces;  // the water's force on each body during the last step, N
  double meanDensityError = 0, worstDensityError = 0;  // rho / rho0 - 1 over the particles shown
  double msPerStep = 0;          // wall-clock time per step since the previous frame
  // With spray: liquid and parcels (water.bin) and the mass and energy budget of the frame.
  bool hasSpray = false;
  WaterFrame water;
  FluidSolver::SprayStats spray;
};

FluidFrame captureFrame(const FluidSimulation& sim, int frame, double msPerStep);

// A whole fluid run. On disk (docs/INTERFACES.md), one folder per run:
//   scene.json, basin.json  the exact input (scene.json points at the basin.json beside it)
//   run.json                settings, timings and per frame: time, density error, bodies
//   particles.bin           per frame the particle positions (replay)
//   surface.bin             per frame the reconstructed water surface mesh (Blender)
//   water.bin               with spray: per frame liquid and spray parcels (FFTWATR2, Blender)
struct FluidRun {
  nlohmann::json scene, basin;  // input files
  nlohmann::json info;          // run.json without "frames"
  std::vector<FluidFrame> frames;
};

// Collects the run of `sim` (its scene, solver settings and the given frames).
FluidRun makeFluidRun(const FluidSimulation& sim, std::vector<FluidFrame> frames, double simulateSeconds);

// Writes the run into dir, reconstructing the water surface of every frame (in parallel).
// progress(done, total) is called after each batch of frames. All files are fsynced.
using Progress = std::function<void(int done, int total)>;
void writeFluidRun(FluidRun& run, const std::string& dir, const Progress& progress = {});

// Writes surface.bin (docs/INTERFACES.md) for `frames` frames; particles(k) gives frame k's
// positions (k = 0 for frame 1). `batch` frames are reconstructed at once, in parallel (1: one
// frame at a time, parallel over its grid blocks, for big runs). Returns the seconds taken.
double writeSurfaceFile(const std::string& path, int frames, const std::function<std::vector<float>(int)>& particles,
                        double spacing, int batch, const Progress& progress = {});

// A new, unused folder name <runsDir>/<YYYY-MM-DD_HH-MM-SS> (_2, _3, ... within one second).
std::string newRunFolder(const std::string& runsDir);

// Saves into a new folder (newRunFolder) and returns it. Never overwrites a run.
std::string saveFluidRun(FluidRun& run, const std::string& runsDir, const Progress& progress = {});

// Reads a saved run back (run.json and particles.bin; surfaces are read per frame).
FluidRun loadFluidRun(const std::string& dir);
SurfaceMesh loadSurfaceFrame(const std::string& dir, int index);  // index 0 = frame 1; no normals

// Run folders under runsDir that contain run.json, newest first.
std::vector<std::string> listFluidRuns(const std::string& runsDir);
}
