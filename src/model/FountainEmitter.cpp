#include "fft/model/FountainEmitter.hpp"
#include <cmath>
namespace fft {

FountainEmitter::FountainEmitter(const Fountain& f, double spacing) : fountain(f), spacing(spacing) {
  Vec3 helper = std::abs(f.direction.z()) < .9 ? Vec3::UnitZ() : Vec3::UnitX();
  Vec3 u = f.direction.cross(helper).normalized();
  Vec3 w = f.direction.cross(u);
  int reach = int(f.radius / spacing), across = int(f.halfWidth / spacing);
  if (f.halfWidth > 0) {
    for (int a = -across; a <= across; ++a)
      for (int b = -reach; b <= reach; ++b) disc.push_back(spacing * (a * u + b * w));
    return;
  }
  for (int a = -reach; a <= reach; ++a)
    for (int b = -reach; b <= reach; ++b) {
      Vec3 offset = spacing * (a * u + b * w);
      if (offset.norm() <= f.radius + 1e-9) disc.push_back(offset);
    }
}

void FountainEmitter::update(FluidSolver& solver, double dt) {
  if (!fountain.enabled) return;
  sinceLastDisc += dt;
  double interval = spacing / fountain.speed;  // time for a disc to move one spacing
  // The tolerance keeps rounding from skipping a step when dt divides the interval exactly
  // (e.g. 3 * dt = interval), which would lower the pump's flow by a whole step per disc.
  if (sinceLastDisc < interval * (1 - 1e-9)) return;
  sinceLastDisc -= interval;

  if (solver.drainedCount() < disc.size()) {
    sinceLastDisc = interval;  // not enough water in the drain yet: try again next step
    return;
  }
  std::vector<Vec3> positions;
  for (const Vec3& offset : disc) positions.push_back(fountain.nozzle + offset);
  solver.respawn(positions, fountain.speed * fountain.direction);
}
}
