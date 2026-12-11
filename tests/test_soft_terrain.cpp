// Soft fruit on the four-rivers terrain: a soft ball (radius 1 m) dropped from 10 m onto flat
// dry ground and onto a gentle slope collides with the terrain's collision mesh (the surface the
// rigid bodies use), not with the plane ground_z below it. Terrain options are process-wide and
// frozen at first use, hence a test program of its own (default lake_scale).
#include "check.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/model/Simulation.hpp"
#include <cmath>
#include <cstdio>

using fft::Vec3;
using fft::LakeTerrain;

namespace {
struct Drop {
  double deepest = 0;          // m, deepest vertex below the terrain (distance to its triangle's plane)
  double squash = 1;           // smallest extent along the terrain normal / diameter
  double rebound = 0;          // m, apex of the centre above the ground after the first impact
  double energyGain = 0;       // J, largest rise of the total energy above its start value
  double height = 0;           // m, centre above the terrain at the end
  double speed = 0;            // m/s at the end
  Vec3 moved = Vec3::Zero();   // horizontal displacement of the centre
};

double clearance(const Vec3& p) {  // above the terrain triangle's plane (m)
  Vec3 n;
  return (p.z() - LakeTerrain::surfaceAt(p.x(), p.y(), n)) * n.z();
}

Drop drop(double x, double y, double seconds) {
  fft::Scene s;
  s.lakeTerrain = true;
  s.ground_z = -12;  // as the showcase: far below the terrain
  s.timestep = 1.0 / 120;
  fft::DeformableMaterial flesh;  // apple flesh of scenes/town_test.json
  flesh.density = 800, flesh.youngs_modulus = 3e5, flesh.poisson_ratio = .3, flesh.damping = .005, flesh.friction = .5;
  s.materials["flesh"] = flesh;
  fft::Body ball;
  ball.id = "ball", ball.kind = "fruit", ball.material = "flesh", ball.radius = 1;
  Vec3 n;
  ball.position = {x, y, LakeTerrain::surfaceAt(x, y, n) + 10};
  s.bodies.push_back(ball);

  fft::Simulation sim(s, "deformable");
  const fft::DeformableBody& mesh = sim.soft->fruits[0].mesh;
  auto energy = [&] { return mesh.kineticEnergy() + mesh.elasticEnergy() + mesh.gravityEnergy(s.gravity); };
  const double start = energy();
  Drop d;
  bool landed = false, leftAgain = false;
  while (sim.time() < seconds) {
    sim.step();
    double lowest = 1e9;
    for (const Vec3& p : mesh.x) lowest = std::min(lowest, clearance(p));
    d.deepest = std::max(d.deepest, -lowest);
    Vec3 c = mesh.centreOfMass(), normal;
    LakeTerrain::surfaceAt(c.x(), c.y(), normal);
    double lo = 1e9, hi = -1e9;
    for (const Vec3& p : mesh.x) lo = std::min(lo, p.dot(normal)), hi = std::max(hi, p.dot(normal));
    d.squash = std::min(d.squash, (hi - lo) / 2);
    bool touching = lowest < .01;
    landed |= touching;
    leftAgain |= landed && !touching;
    if (leftAgain && !touching) d.rebound = std::max(d.rebound, clearance(c));
    d.energyGain = std::max(d.energyGain, energy() - start);
  }
  const fft::Body& stand = sim.world.bodies[0];
  d.height = clearance(stand.position), d.speed = stand.velocity.norm();
  d.moved = stand.position - ball.position;
  d.moved.z() = 0;
  return d;
}
}  // namespace

int main() {
  std::setvbuf(stdout, nullptr, _IONBF, 0);
  // Flat dry ground south of the lake (lake_scale 1): level within 0.01 degrees over 3 m.
  const double fx = -4, fy = -40;
  // A gentle dry slope north of the lake, about 9 degrees, falling towards -y.
  const double sx = 12.8, sy = 46.3;
  Vec3 n;
  for (double dx : {-3., 0., 3.})
    for (double dy : {-3., 0., 3.}) {
      require(LakeTerrain::sample(fx + dx, fy + dy).surface <= LakeTerrain::sample(fx + dx, fy + dy).bed, "Flat spot must be dry");
      LakeTerrain::surfaceAt(fx + dx, fy + dy, n);
      require(n.z() > .99999, "Flat spot must be level");
    }
  LakeTerrain::surfaceAt(sx, sy, n);
  double slope = std::acos(n.z()) * 180 / M_PI;
  Vec3 downhill(n.x(), n.y(), 0);
  downhill.normalize();
  require(slope > 5 && slope < 15 && LakeTerrain::sample(sx, sy).surface <= LakeTerrain::sample(sx, sy).bed, "Slope spot: dry, 5-15 degrees");

  Drop flat = drop(fx, fy, 8);
  std::printf("flat: deepest vertex %.4f m below the terrain, squashed to %.2f of its diameter, rebound apex %.2f m (centre), "
              "energy gain %.3g J, at rest %.3f m above the terrain (speed %.3f m/s)\n",
              flat.deepest, flat.squash, flat.rebound, flat.energyGain, flat.height, flat.speed);
  require(flat.deepest < .03, "Flat: no vertex more than 3 cm below the terrain");
  require(flat.squash < .7, "Flat: the ball must squash visibly at impact");
  require(flat.rebound > 1.5, "Flat: the ball must rebound");
  require(flat.energyGain <= 1e-6 * 3.2e5, "Flat: the energy must not increase");
  require(flat.height > .7 && flat.height < 1.05 && flat.speed < .5, "Flat: the ball must come to rest on the terrain");

  Drop hill = drop(sx, sy, 4);
  double down = hill.moved.dot(downhill);
  std::printf("slope %.1f deg: deepest vertex %.4f m, squashed to %.2f, rebound apex %.2f m, energy gain %.3g J, "
              "moved %.2f m downhill (%.2f m sideways), %.3f m above the terrain\n",
              slope, hill.deepest, hill.squash, hill.rebound, hill.energyGain, down, (hill.moved - down * downhill).norm(), hill.height);
  require(hill.deepest < .03, "Slope: no vertex more than 3 cm below the terrain");
  require(hill.squash < .7 && hill.rebound > 1.5, "Slope: squash and rebound");
  require(hill.energyGain <= 1e-6 * 3.4e5, "Slope: the energy must not increase");
  require(down > 2 && hill.height > .5 && hill.height < 1.5, "Slope: the ball must roll or slide downhill on the terrain");
}
