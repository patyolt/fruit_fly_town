#include "check.hpp"
#include "fft/solvers/RigidBodySolver.hpp"

namespace {
fft::Body brick(const std::string& id, const fft::Vec3& centre) {
  fft::Body b;
  b.id = id, b.shape = "box", b.bond_group = "wall";
  b.size = fft::Vec3(.45, .22, .15), b.position = centre;
  b.mass = 1900 * .45 * .22 * .15;
  b.friction = .6, b.static_friction = .8, b.restitution = .05;
  return b;
}
fft::Scene world(double strength) {
  fft::Scene s;
  s.timestep = 1. / 240, s.solver_iterations = 10, s.bond_strength = strength, s.sleeping = true;
  return s;
}
constexpr double kH = .15 - 1e-4;  // course height, resting overlap of the solver
void run(fft::RigidBodySolver& solver, fft::Scene& s, double seconds) {
  for (int k = 0; k < int(seconds / s.timestep + .5); ++k) solver.step(s, s.timestep);
}
}  // namespace

int main() {
  // 1. A tall bonded column (60 courses, 9 m) is one rigid body: it stands still. Loose, the
  //    same column would compress and creep under the contact solver (docs/RIGID_BODY.md 10).
  {
    fft::Scene s = world(1e4);
    for (int k = 0; k < 60; ++k) s.bodies.push_back(brick("c" + std::to_string(k), {0, 0, .075 + k * kH}));
    fft::RigidBodySolver solver;
    double top = s.bodies.back().position.z();
    run(solver, s, 2);
    require(solver.bondNetwork().intactBonds() == 59, "Every course is bonded to the next and none breaks");
    require(solver.bondNetwork().clusterCount() == 1, "The column is one cluster");
    require(std::abs(s.bodies.back().position.z() - top) < 1e-3, "A bonded column stands still");
  }

  // 2. Load paths: a row of 6 bricks bonded sideways to the top of an anchored column (a cantilever).
  //    Strong mortar carries it; weak mortar tears and the row falls.
  for (double strength : {1e6, 50.}) {
    fft::Scene s = world(strength);
    for (int k = 0; k < 4; ++k) s.bodies.push_back(brick("c" + std::to_string(k), {0, 0, .075 + k * kH}));
    s.bodies.front().fixed = true;  // anchored: the column cannot tip over
    for (int k = 1; k <= 6; ++k) s.bodies.push_back(brick("r" + std::to_string(k), {k * .46, 0, .075 + 3 * kH}));
    fft::RigidBodySolver solver;
    double tip = s.bodies.back().position.z();
    run(solver, s, 1);
    double drop = tip - s.bodies.back().position.z();
    if (strength > 1e5) require(drop < 2e-3 && solver.bondNetwork().clusterCount() == 1, "Strong bonds carry a cantilever");
    else require(drop > .2, "Weak bonds tear under the cantilever's weight and the row falls");
  }

  // 3. Impacts: a ball thrown at a bonded wall (8 x 10 bricks) knocks bricks out; the rest of
  //    the wall stays bonded. With unbreakable mortar the whole wall takes the blow.
  for (double strength : {1e4, 1e9}) {
    fft::Scene s = world(strength);
    for (int row = 0; row < 10; ++row)
      for (int k = 0; k < 8; ++k)
        s.bodies.push_back(brick("w" + std::to_string(row) + "_" + std::to_string(k),
                                 {(k - 3.5) * .46 + (row % 2) * .23, 0, .075 + row * kH}));
    fft::Body ball;
    ball.id = "ball", ball.radius = .2, ball.mass = 40, ball.position = {.1, -3, .8}, ball.velocity = {0, 20, 0};
    s.gravity = fft::Vec3::Zero();  // a straight throw; the wall stands on the ground
    s.bodies.push_back(ball);
    fft::RigidBodySolver solver;
    int bonds = 0;
    run(solver, s, .05);
    bonds = solver.bondNetwork().intactBonds();
    run(solver, s, .3);
    double moved = 0;
    for (size_t i = 0; i + 1 < s.bodies.size(); ++i) moved = std::max(moved, std::abs(s.bodies[i].position.y()));
    if (strength < 1e5) {
      require(solver.bondNetwork().intactBonds() < bonds, "The ball breaks bonds");
      require(moved > .1, "Knocked-out bricks fly");
      require(solver.bondNetwork().intactBonds() > bonds / 2, "Most of the wall stays bonded");
    } else {
      require(solver.bondNetwork().intactBonds() == bonds, "Unbreakable mortar never breaks");
    }
  }

  // 4. Two clusters meet: a bonded beam (3 bricks side by side) dropped onto a bonded column
  //    comes to rest on top of it (cluster-cluster contacts through the part grids).
  {
    fft::Scene s = world(1e9);
    for (int k = 0; k < 4; ++k) s.bodies.push_back(brick("c" + std::to_string(k), {0, 0, .075 + k * kH}));
    for (int k = -1; k <= 1; ++k) {
      s.bodies.push_back(brick("beam" + std::to_string(k + 1), {k * .45, 0, .075 + 4 * kH + .2}));
      s.bodies.back().bond_group = "beam";
    }
    fft::RigidBodySolver solver;
    run(solver, s, 1.5);
    require(solver.bondNetwork().clusterCount() == 2, "Column and beam are two clusters");
    double beam = s.bodies[5].position.z(), top = s.bodies[3].position.z();
    require(std::abs(beam - top - kH) < 2e-3, "The beam rests on the column");
    require(std::abs(s.bodies[4].position.z() - beam) < 2e-3, "The beam stays level");
  }

  // 5. A ball inside a bonded U (a floor row with a column at each end) rests on the floor: a
  //    sphere touches the parts themselves, not the cluster's proxy box (which encloses it).
  {
    fft::Scene s = world(1e9);
    for (int k = 0; k < 6; ++k) s.bodies.push_back(brick("f" + std::to_string(k), {(k - 2.5) * .46, 0, .075}));
    for (int side : {-1, 1})
      for (int k = 1; k <= 6; ++k) s.bodies.push_back(brick("u" + std::to_string(side) + std::to_string(k), {side * 2.5 * .46, 0, .075 + k * kH}));
    fft::Body ball;
    ball.id = "ball", ball.radius = .1, ball.mass = 3, ball.position = {0, 0, .15 + .1 + .001};
    s.bodies.push_back(ball);
    fft::RigidBodySolver solver;
    run(solver, s, 1);
    require(std::abs(s.bodies.back().position.z() - .25) < 2e-3, "A ball rests on a bonded floor");
  }
  return 0;
}
