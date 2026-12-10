// The four-rivers terrain with a half-size lake (terrain_options.lake_scale = 0.5). Terrain
// options are process-wide and frozen at first use, hence a test program of its own.
#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/LakeTerrain.hpp"
#include <cmath>
#include <iostream>
#include <utility>

using namespace fft;
using json = nlohmann::json;

double ellipse(double x, double y, double scale) {
  double angle = std::atan2(y, x);
  return std::hypot(x / (40 * scale), y / (28 * scale)) * (1 + .018 * std::sin(3 * angle) + .012 * std::cos(5 * angle));
}
bool wet(double x, double y) {
  auto s = LakeTerrain::sample(x, y);
  return s.surface > s.bed;
}

int main() {
  const double scale = .5;
  bool rejected = false;
  try {
    parseScene(json::parse(R"({"terrain":"four_rivers_v1","terrain_options":{"lake_scale":0.3},"bodies":[]})"));
  } catch (const std::runtime_error&) { rejected = true; }
  require(rejected, "lake_scale below 0.4 must be rejected");
  Scene scene = parseScene(json::parse(R"({"terrain":"four_rivers_v1","terrain_options":{"lake_scale":0.5},"bodies":[]})"));
  require(LakeTerrain::lakeScale() == scale, "Scene sets lake_scale");
  require(sceneToJson(scene)["terrain_options"] == json{{"lake_scale", scale}}, "lake_scale round trip");

  // Well inside the new lake: the scaled 7 m bowl, water up to 0.
  for (auto [x, y] : {std::pair{10., 0.}, {0., 9.}, {-12., -5.}}) {
    auto s = LakeTerrain::sample(x, y);
    require(s.surface == 0 && near(s.bed, 7 * (std::pow(ellipse(x, y, scale), 2.4) - 1), 1e-9), "Lake depth");
  }
  rejected = false;
  try { LakeTerrain::setLakeScale(.75); } catch (const std::logic_error&) { rejected = true; }
  require(rejected, "lake_scale is frozen at first terrain use");

  // The ring freed by the smaller lake: dry, near the 0.55 m shore flat, nearly level.
  for (auto [x, y] : {std::pair{30., 0.}, {0., -22.}, {-25., 10.}, {-20., 20.}, {25., -15.}}) {
    require(ellipse(x, y, 1) < 1 && ellipse(x, y, scale) > 1.2, "Point in the freed ring");
    auto s = LakeTerrain::sample(x, y);
    require(s.bed == s.surface && std::abs(s.bed - .55) < 1, "Freed ring is dry flat ground");
    double dx = LakeTerrain::sample(x + 1, y).bed - LakeTerrain::sample(x - 1, y).bed;
    double dy = LakeTerrain::sample(x, y + 1).bed - LakeTerrain::sample(x, y - 1).bed;
    require(std::hypot(dx, dy) / 2 < .15, "Freed ring is nearly level");
  }

  // Each river is wet along its centreline from the head to the new shore, and its bed
  // falls steadily downstream along the lengthened lower reach.
  constexpr double rivers[][3] = {{-1, 0, 42}, {-.2, .9797958971132712, 30}, {.64, .7683749084919419, 33}, {.76, -.6499230723708769, 35}};
  for (const auto& river : rivers) {
    double ux = river[0], uy = river[1], oldMouth = river[2];
    double mouth = oldMouth - (1 - scale) / ellipse(ux, uy, 1);
    auto at = [&](double t) {
      double bend = 1.5 * std::sin((t - 42) * .075);
      return LakeTerrain::sample(t * ux - bend * uy, t * uy + bend * ux);
    };
    double shore = scale / ellipse(ux, uy, 1);  // ellipse() is proportional to the distance
    require(mouth > shore && mouth < shore + 2, "Mouth just past the new shore");
    for (double t = mouth - 3; t <= 106.5; t += .25) {
      if (ux == -1 && t > 72 && t < 79) continue;  // the waterfall face
      auto s = at(t);
      require(s.surface > s.bed, "River wet from its head to the lake");
    }
    double top = ux == -1 ? 56 : oldMouth + 10, previous = -1e9;
    for (double t = mouth + 1; t <= top; t += .25) {
      double bed = at(t).bed;
      require(bed > previous, "River bed falls steadily downstream");
      previous = bed;
    }
  }

  const auto& stones = LakeTerrain::rocks();
  require(stones.size() == 100, "100 boulders");
  for (const auto& rock : stones) require(!wet(rock.x, rock.y), "Boulder in water");

  // The tower sites keep their dry, flat grass pads.
  constexpr double towers[][3] = {{-60, -38, 1}, {-33, -36, 1}, {-8, -40, 1}, {-45, -62, 1}, {-20, -63, 1}, {59, -12, 2.5}, {70, 16, 3.5}};
  for (const auto& tower : towers)
    for (double y = -5; y <= 5; y += .5)
      for (double x = -5; x <= 5; x += .5) {
        auto s = LakeTerrain::sample(tower[0] + x, tower[1] + y);
        require(s.bed == s.surface && near(s.bed, tower[2], 1e-9) && s.cover == LakeTerrain::Grass, "Tower site unchanged");
      }
  std::cout << "Lake scale 0.5: lake, freed ring, rivers, boulders and tower sites OK\n";
}
