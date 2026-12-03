// The whole scene at once (scenes/town_test.json, scripts/make_test_town.py): water with rigid
// bodies and soft fruit, a building hit by projectiles, flies biting fruit. Checks that every
// engine takes part and the coupled result is physical; prints what it measures.
#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <cstdio>

using fft::Vec3;

namespace {
const fft::Body& body(const fft::Simulation& sim, const std::string& id) {
  for (const auto& b : sim.world.bodies)
    if (b.id == id) return b;
  throw std::runtime_error("no body " + id);
}

void run(bool gpu) {
  fft::Scene scene = fft::loadScene(FFT_SOURCE_DIR "/scenes/town_test.json");
  scene.water_on_gpu = gpu;
  fft::Simulation sim(scene);
  require(sim.water && sim.soft && sim.soft->fruits.size() == 2, "Water and two soft fruits must be built");
  double houseFloor = body(sim, "house-1-floor").position.z();
  double lowestPlum = 1e9;
  for (int frame = 1; frame <= 120; ++frame) {  // 4 s
    sim.advanceTo(frame / 30.0);
    const auto& plum = sim.soft->fruits[0];
    lowestPlum = std::min(lowestPlum, plum.mesh.extent(2) / (2 * plum.radius));
  }
  double surface = 0, sum = 0;
  const auto& w = *sim.water->solver;
  size_t n = 0, pool = 0;
  for (size_t i = 0; i < w.size(); ++i) {
    if (!w.isActive(i)) continue;
    require(w.positions()[i].allFinite(), "NaN in the water");
    sum += w.densities()[i] / 1000 - 1, ++n;
    if (w.positions()[i].head<2>().norm() > .3 && w.positions()[i].z() < .6) surface = std::max(surface, w.positions()[i].z()), ++pool;
  }
  const auto &crate = body(sim, "crate"), &stone = body(sim, "stone"), &plum = body(sim, "plum");
  std::printf("%s: crate z %.3f (surface %.3f), stone z %.3f (floor + r 0.25), plum z %.3f, squashed to %.0f%% of its diameter, "
              "house floor %.2f -> %.2f m, water density %+.2f%%, coupled %zu\n",
              gpu ? "GPU" : "CPU", crate.position.z(), surface, stone.position.z(), plum.position.z(), 100 * lowestPlum, houseFloor,
              body(sim, "house-1-floor").position.z(), 100 * sum / double(n), sim.water->coupled.size());
  require(std::abs(crate.position.z() - surface) < .08, "The wooden crate must float at the surface");
  require(std::abs(stone.position.z() - .25) < .03, "The stone must sink to the basin floor");
  require(std::abs(plum.position.z() - surface) < .1, "The soft plum must float");
  require(lowestPlum < .97, "The soft plum must squash when it hits the water");
  require(body(sim, "house-1-floor").position.z() < houseFloor - .3, "The projectiles must bring the house down");
  require(std::abs(sum / double(n)) < .03, "The water must stay within 3% of its rest density");
  fft::Body apple = body(sim, "apple");
  require(apple.radius < .1, "Flies must have bitten the apple");
  nlohmann::json frame = fft::snapshot(sim, 121);
  bool basinInFrame = false;
  for (const auto& b : frame["bodies"]) basinInFrame |= b["id"].get<std::string>().rfind("basin", 0) == 0;
  require(frame.contains("soft") && frame["soft"].size() == 2 && !basinInFrame, "Frames: soft meshes yes, basin boxes no");
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  run(false);
  if (fft::FluidSolver::gpuAvailable()) run(true);
}
