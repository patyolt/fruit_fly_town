// Village buildings (Village): every design and variant stands on flat ground as bonded
// clusters without overlaps, settles within 2 mm and sleeps under the showcase's solver
// settings; a heavy ball brings the cottage's roof down; "village" in a scene file adds them.
// Optional argument: a kind name (e.g. crow_step_cottage) to check only that design.
#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include "fft/model/Village.hpp"
#include "fft/solvers/BoxContact.hpp"
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <map>
#include <set>
#include <string>

using namespace fft;
using Kind = Village::Kind;

namespace {
// The showcase's rigid settings (scenes/four_rivers.json) on flat ground.
Scene flatScene(const Village::Building& building, const std::string& group) {
  Scene s;
  s.timestep = 1. / 90, s.rigid_substeps = 3, s.solver_iterations = 10;
  s.bond_strength = 1e4, s.sleeping = true, s.enable_fly = false, s.enable_biting = false;
  Village::addMaterials(s);
  s.bodies = Village::bodies(building, group, Vec3(3, -2, 0), .3);
  s.validate();
  return s;
}

// Deepest overlap of two parts (or of a part and the ground), m.
double deepestOverlap(const std::vector<Body>& bodies, std::string& where) {
  size_t n = bodies.size();
  std::vector<Vec3> lo(n), hi(n);
  std::vector<size_t> order(n);
  double deepest = 0;
  for (size_t i = 0; i < n; ++i) {
    bodies[i].bounds(lo[i], hi[i]), order[i] = i;
    if (-lo[i].z() > deepest) deepest = -lo[i].z(), where = bodies[i].id + " / ground";
  }
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return lo[a].x() < lo[b].x(); });
  for (size_t p = 0; p < n; ++p)
    for (size_t q = p + 1; q < n && lo[order[q]].x() <= hi[order[p]].x(); ++q) {
      size_t i = order[p], k = order[q];
      if (lo[i].y() > hi[k].y() || lo[k].y() > hi[i].y() || lo[i].z() > hi[k].z() || lo[k].z() > hi[i].z()) continue;
      for (const ContactPoint& c : boxBoxContacts(bodies[i], bodies[k]))
        if (c.depth > deepest) deepest = c.depth, where = bodies[i].id + " / " + bodies[k].id;
    }
  return deepest;
}

struct Design {
  Kind kind;
  int variant;
  double parameter;
  int clusters;  // bonded clusters of free parts (the market hall's two tables stand loose)
};
}  // namespace

int main(int argc, char** argv) {
  std::string only = argc > 1 ? argv[1] : "";
  std::vector<Design> designs;
  for (Kind k : {Kind::CrowStepCottage, Kind::HalfTimberedHouse, Kind::StoneHut})
    for (int v = 0; v < 3; ++v) designs.push_back({k, v, 0, 1});
  designs.push_back({Kind::ShortTower, 0, 1, 1});
  designs.push_back({Kind::ShortTower, 0, 2, 1});
  designs.push_back({Kind::MarketHall, 0, 0, 3});
  designs.push_back({Kind::Well, 0, 0, 1});
  designs.push_back({Kind::MarketStall, 0, 0, 1});
  designs.push_back({Kind::FootBridge, 0, 8, 1});
  designs.push_back({Kind::FootBridge, 0, 14, 1});
  designs.push_back({Kind::Fence, 0, 8, 1});
  designs.push_back({Kind::LampPost, 0, 0, 1});

  std::printf("%-20s %3s %5s %12s %6s %6s %5s %6s %8s %8s %6s %8s\n", "design", "var", "param", "footprint", "height", "bodies",
              "sills", "clust", "overlap", "moved", "asleep", "fruit");
  for (const Design& d : designs) {
    if (!only.empty() && only != Village::name(d.kind)) continue;
    Village::Building building = Village::make(d.kind, d.variant, d.parameter);
    Scene scene = flatScene(building, "house0");
    std::string where;
    double overlap = deepestOverlap(scene.bodies, where);
    if (overlap > 1e-3) std::cerr << Village::name(d.kind) << " " << d.variant << ": overlap " << overlap << " at " << where << '\n';
    require(overlap <= 1e-3, "Village parts overlap by more than 1 mm");
    require(!building.sills.empty() || d.kind == Kind::Well || d.kind == Kind::FootBridge || d.kind == Kind::Fence ||
                d.kind == Kind::LampPost,
            "Houses, halls and stalls offer sills");

    // A fruit (0.2 m sphere) on every sill: it must stay there.
    size_t parts = scene.bodies.size();
    Eigen::Matrix3d turn = Eigen::AngleAxisd(.3, Vec3::UnitZ()).toRotationMatrix();
    for (size_t k = 0; k < building.sills.size(); ++k) {
      Body fruit;
      fruit.id = "fruit" + std::to_string(k), fruit.shape = "sphere", fruit.radius = .2, fruit.mass = 15;
      fruit.position = Vec3(3, -2, 0) + turn * building.sills[k].position;
      scene.bodies.push_back(fruit);
    }
    Simulation sim(scene, "rigid");
    sim.step();
    const BondNetwork& bonds = sim.rigidSolver.bondNetwork();
    std::set<int> clusters;
    int loose = 0;
    for (size_t i = 0; i < parts; ++i) {
      int c = bonds.clusterOf(int(i));
      if (c < 0 && !sim.world.bodies[i].fixed) {
        ++loose;
        std::cerr << "  loose: " << sim.world.bodies[i].id << '\n';
      }
      if (c >= 0) clusters.insert(c);
    }
    std::vector<Vec3> start;
    for (const Body& b : sim.world.bodies) start.push_back(b.position);
    sim.advanceTo(3);
    double moved = 0;
    std::string mover;
    int awake = 0;
    double fruitMoved = 0;
    for (size_t i = 0; i < sim.world.bodies.size(); ++i) {
      double m = (sim.world.bodies[i].position - start[i]).norm();
      if (i >= parts) {
        fruitMoved = std::max(fruitMoved, m);
        if (!sim.rigidSolver.isAsleep(sim.world.bodies[i].id)) ++awake;
        continue;
      }
      if (m > moved) moved = m, mover = sim.world.bodies[i].id;
      if (!sim.world.bodies[i].fixed && !sim.rigidSolver.isAsleep(sim.world.bodies[i].id)) ++awake;
    }
    char footprint[32];
    std::snprintf(footprint, sizeof footprint, "%.1fx%.1f", 2 * building.halfX, 2 * building.halfY);
    std::printf("%-20s %3d %5g %12s %6.2f %6zu %5zu %6zu %8.1e %8.1e %6s %8.1e\n", Village::name(d.kind).c_str(), d.variant,
                d.parameter, footprint, building.height, building.parts.size(), building.sills.size(), clusters.size(),
                overlap, moved, awake ? "no" : "yes", fruitMoved);
    std::fflush(stdout);
    if (moved > 2e-3) std::cerr << "  moved most: " << mover << '\n';
    require(loose == 0, "Every part is bonded");
    require(int(clusters.size()) == d.clusters, "Unexpected number of bonded clusters");
    require(moved <= 2e-3, "A part moved more than 2 mm while settling");
    require(awake == 0, "The building and its fruit are asleep after 3 s");
    require(fruitMoved < .02, "A fruit on a sill stays there");
  }

  // Destructive check: a 1.5 t ball (radius 0.6 m, like the showcase's flies) at 24 m/s into the cottage.
  if (only.empty() || only == "crow_step_cottage" || only == "impact") {
    Scene s = flatScene(Village::make(Kind::CrowStepCottage), "house0");
    s.bodies = Village::bodies(Village::make(Kind::CrowStepCottage), "house0", Vec3::Zero(), 0);
    double roofStart = 0;
    int roofParts = 0;
    for (const Body& b : s.bodies)
      if (b.id.find("-roof-") != std::string::npos) roofStart += b.position.z(), ++roofParts;
    roofStart /= roofParts;
    Body ball;
    ball.id = "ball", ball.shape = "sphere", ball.radius = .6, ball.mass = 1500;
    // Into the back wall at the corner of the -y gable: the gable loses its corner, tears
    // progressively, and the purlins it carries come down with the roof. (A hit in the middle
    // of a gable punches a hole that the running bond corbels over; the roof may stay up.)
    ball.position = Vec3(-7, -3.6, 1.4), ball.velocity = Vec3(24, 0, 0);
    s.bodies.push_back(ball);
    std::vector<Vec3> start;
    for (const Body& b : s.bodies) start.push_back(b.position);
    Simulation sim(s, "rigid");
    sim.step();
    int bondsBefore = sim.rigidSolver.bondNetwork().intactBonds();
    double fastest = 0, furthest = 0;
    while (sim.time() < 4 - 1e-9) {
      sim.step();
      for (size_t i = 0; i + 1 < sim.world.bodies.size(); ++i)
        fastest = std::max(fastest, sim.world.bodies[i].velocity.norm());
    }
    double roofEnd = 0;
    for (size_t i = 0; i + 1 < sim.world.bodies.size(); ++i) {
      const Body& b = sim.world.bodies[i];
      furthest = std::max(furthest, (b.position - start[i]).norm());
      if (b.id.find("-roof-") != std::string::npos) roofEnd += b.position.z();
    }
    roofEnd /= roofParts;
    int bondsAfter = sim.rigidSolver.bondNetwork().intactBonds();
    std::cout << "Impact: bonds " << bondsBefore << " -> " << bondsAfter << ", roof mean height " << roofStart << " -> "
              << roofEnd << " m, fastest part " << fastest << " m/s, furthest " << furthest << " m" << std::endl;
    require(bondsAfter < bondsBefore, "The ball breaks bonds");
    require(roofEnd < roofStart - .3, "The roof comes down");
    require(fastest < 60 && furthest < 40, "The cottage collapses rather than explodes");
  }

  // Scene files: "village" adds every entry as its own bond group with the village materials.
  if (only.empty()) {
    Scene s = parseScene(nlohmann::json::parse(R"({"schema_version":1,"settings":{"ground_z":0.5},"bodies":[],
      "village":[{"kind":"stone_hut","variant":1,"position":[4,5],"yaw_degrees":90},
                 {"kind":"lamp_post","position":[-3,0]}]})"));
    size_t hut = Village::make(Kind::StoneHut, 1).parts.size(), lamp = Village::make(Kind::LampPost).parts.size();
    require(s.bodies.size() == hut + lamp, "Every village part is a body");
    require(s.bodies.front().bond_group == "house0" && s.bodies.back().bond_group == "prop1", "Group per entry");
    require(s.bodies.front().id.rfind("house0-stone-", 0) == 0, "The look is part of the id");
    require(s.materials.count("village_stone") && s.materials.count("village_wood"), "Village materials");
    double lowest = 1e9;
    for (const Body& b : s.bodies) {
      Vec3 lo, hi;
      b.bounds(lo, hi);
      lowest = std::min(lowest, lo.z());
    }
    require(std::abs(lowest - .5) < 1e-3, "Village stands on ground_z");
    bool fixedFooting = false;
    for (const Body& b : s.bodies) fixedFooting |= b.bond_group == "prop1" && b.fixed;
    require(fixedFooting, "The lamp post's footing is fixed");
  }
  return 0;
}
