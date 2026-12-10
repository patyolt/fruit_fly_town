// Village buildings and props from rigid boxes (bonded by face contact). See Village.hpp.
#include "fft/model/Village.hpp"
#include "fft/model/TowerTown.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace fft {
namespace {
using Part = Village::Part;
using Building = Village::Building;
using Sill = Village::Sill;
using Interval = std::pair<double, double>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSlop = 1e-4;     // m: stacked parts overlap this much (resting contact), as TowerTown
constexpr double kJoint = .01;     // m: mortar joint between the units of a course
constexpr double kGap = .005;      // m: joint between timbers
constexpr double kRoofGap = .008;  // m: joint between roof strips (bonds form up to 12 mm)
constexpr double kFruit = .2;      // m: radius of the fruit a sill holds
constexpr int kBrick = Village::Brick, kWood = Village::Wood, kStone = Village::Stone;
double rad(double degrees) { return degrees * kPi / 180; }

void add(Building& b, const Vec3& centre, const Vec3& size, int material, const char* look,
         const Vec3& rotation = Vec3::Zero(), bool fixed = false) {
  b.parts.push_back({centre, size, rotation, material, look, fixed});
}
// Axis-aligned box between two corners.
void span(Building& b, const Vec3& lo, const Vec3& hi, int material, const char* look, bool fixed = false) {
  add(b, (lo + hi) / 2, hi - lo, material, look, Vec3::Zero(), fixed);
}

// A straight wall along x (axis 0) or y (axis 1); `line`: the lateral coordinate of its centre
// plane, `out`: the outward side (+1/-1).
struct Wall {
  int axis;
  double line;
  int out;
  Vec3 at(double along, double lateral, double z) const {
    return axis == 0 ? Vec3(along, lateral, z) : Vec3(lateral, along, z);
  }
  Vec3 outward() const { return axis == 0 ? Vec3(0, out, 0) : Vec3(out, 0, 0); }
};
// Box over [a0, a1] along the wall and [z0, z1], `depth` across it, `shift` outward of the centre plane.
void wallBox(Building& b, const Wall& w, double a0, double a1, double z0, double z1, double depth, int material,
             const char* look, double shift = 0) {
  Vec3 size = w.axis == 0 ? Vec3(a1 - a0, depth, z1 - z0) : Vec3(depth, a1 - a0, z1 - z0);
  add(b, w.at((a0 + a1) / 2, w.line + w.out * shift, (z0 + z1) / 2), size, material, look);
}

// Units for a wall course from a0 to a1 (TowerTown's lay): units of `length` with `joint`s, the
// first one `first` long (a half unit staggers the joints of alternate courses), the last cut to
// fit; a short remainder is split over the last two so that none is shorter than `minimum`.
struct Units {
  double length, depth, height, minimum;
  int material;
  const char* look;
};
void lay(Building& b, const Wall& w, double a0, double a1, double bottom, const Units& u, double first) {
  if (a1 - a0 < u.minimum - 1e-9) {
    if (a1 - a0 > .02) throw std::logic_error("Village: wall segment too short for a unit");
    return;
  }
  double p = a0;
  for (bool start = true; p < a1 - u.minimum + 1e-9; start = false) {
    double length = std::min(start ? first : u.length, a1 - p);
    double remainder = a1 - (p + length + kJoint);
    if (remainder > 0 && remainder < u.minimum) length = (a1 - p - kJoint) / 2;
    wallBox(b, w, p, p + length, bottom, bottom + u.height, u.depth, u.material, u.look);
    p += length + kJoint;
  }
}
// The same around openings: nothing is laid in the `blocked` intervals.
void layAround(Building& b, const Wall& w, double a0, double a1, double bottom, const Units& u, double first,
               std::vector<Interval> blocked) {
  std::sort(blocked.begin(), blocked.end());
  double p = a0;
  for (const auto& [lo, hi] : blocked) {
    if (hi <= p) continue;
    if (lo > p) lay(b, w, p, std::min(lo, a1), bottom, u, first);
    p = std::max(p, hi);
  }
  if (p < a1) lay(b, w, p, a1, bottom, u, first);
}

// ------------------------------------------------------------------ pitched roofs
// Ridge along y at x = 0; the top surface is at `ridge` on the ridge line and falls by
// tan(pitch) per metre to both sides. Side s = +1 is x > 0. A point of the roof is given by u,
// its distance from the ridge down the slope, and its depth below the top surface.
struct Roof {
  double pitch, ridge, thick, width;
  double top(double x) const { return ridge - std::abs(x) * std::tan(pitch); }
  double underside(double x) const { return top(x) - thick / std::cos(pitch); }
  Vec3 point(int s, double u, double depth, double y) const {
    double c = std::cos(pitch), sn = std::sin(pitch);
    return Vec3(s * u * c, y, ridge - u * sn) - depth * Vec3(s * sn, 0, c);
  }
};
// A box lying in the roof plane: [u0, u1] down the slope, d0..d1 below the top surface, [y0, y1].
void slab(Building& b, const Roof& r, int s, double u0, double u1, double d0, double d1, double y0, double y1,
          int material, const char* look) {
  add(b, r.point(s, (u0 + u1) / 2, (d0 + d1) / 2, (y0 + y1) / 2), Vec3(u1 - u0, y1 - y0, d1 - d0), material, look,
      Vec3(0, s * r.pitch, 0));
}
// Where the two top strips meet: the right one (s = +1) starts this far down its slope, so that
// it stays below the left one, which runs past the ridge over it (a lapped ridge, `lip` beyond).
double ridgeStart(double pitch, double thick) {
  double s2 = std::sin(2 * pitch);
  return std::max(thick / s2, thick * std::tan(pitch)) + .004 / s2;
}
double ridgeLip(double pitch, double thick) { return ridgeStart(pitch, thick) + thick * std::tan(pitch) + .02; }
// Roof strips from the ridge down both slopes until their top outer edge reaches |x| = eave, each
// strip one box per y interval of `lengths` (end to end, bonded through their end faces).
// Neighbouring strips share their long narrow faces. Returns the height of the ridge lip.
double roofStrips(Building& b, const Roof& r, double eave, const std::vector<Interval>& lengths,
                  const char* look = "roof") {
  double start = ridgeStart(r.pitch, r.thick), lip = ridgeLip(r.pitch, r.thick);
  for (int s : {1, -1}) {
    double u = s > 0 ? start : -lip;
    for (bool first = true;; first = false) {
      double u1 = (s < 0 && first ? 0 : u) + r.width;
      for (const auto& [y0, y1] : lengths) slab(b, r, s, u, u1, 0, r.thick, y0, y1, kWood, look);
      if (u1 * std::cos(r.pitch) >= eave) break;
      u = u1 + kRoofGap;
    }
  }
  return r.ridge + lip * std::sin(r.pitch);
}
// A purlin under the strips, turned like them so that they lie flat on its top face.
void purlin(Building& b, const Roof& r, int s, double u, double width, double depth, double y0, double y1) {
  slab(b, r, s, u - width / 2, u + width / 2, r.thick - kSlop, r.thick - kSlop + depth, y0, y1, kWood, "timber");
}

// ------------------------------------------------------------------ masonry shells
// A rectangular shell (outer half extents A, B) of `courses` courses with alternating
// through-corners (TowerTown): faces 0, 1 run along x at y = -/+, faces 2, 3 along y at x = -/+.
struct Opening {
  int face;
  double centre, width;
  int sill, lintel;  // courses: opening above `sill` (-1: a door from the ground) below `lintel`
};
struct Masonry {
  Units unit;
  double bearing;          // lintel bearing on each side of an opening
  bool sills;              // a timber sill in the sill course (else the course below is the sill)
  int lintelMaterial;
  const char* lintelLook;
};
std::array<Wall, 4> shellWalls(double A, double B, double t) {
  return {Wall{0, -(B - t / 2), -1}, Wall{0, B - t / 2, 1}, Wall{1, -(A - t / 2), -1}, Wall{1, A - t / 2, 1}};
}
double courseBottom(int course, double height) { return -kSlop + course * (height - kSlop); }

// The openings of course `course` on `face`: intervals kept free, sills and lintels added.
std::vector<Interval> openingsIn(Building& b, const Wall& w, const std::vector<Opening>& openings, int face,
                                 int course, const Masonry& m) {
  std::vector<Interval> blocked;
  double bottom = courseBottom(course, m.unit.height), top = bottom + m.unit.height;
  for (const Opening& o : openings) {
    if (o.face != face) continue;
    double lo = o.centre - o.width / 2, hi = o.centre + o.width / 2;
    if (course > o.sill && course < o.lintel) blocked.push_back({lo, hi});
    if (course == o.sill && m.sills) {
      blocked.push_back({lo, hi});
      // Timber sill: projects 8 cm outward; a fruit rests on its middle.
      wallBox(b, w, lo + kJoint, hi - kJoint, bottom, top, m.unit.depth + .08, kWood, "timber", .04);
      b.sills.push_back({w.at(o.centre, w.line + w.out * .04, top + kFruit + .002), w.outward()});
    } else if (course == o.sill) {
      b.sills.push_back({w.at(o.centre, w.line, top + kFruit + .002), w.outward()});
    }
    if (course == o.lintel) {
      double l0 = lo - m.bearing, l1 = hi + m.bearing;
      blocked.push_back({l0 - kJoint, l1 + kJoint});
      wallBox(b, w, l0, l1, bottom, top, m.unit.depth, m.lintelMaterial, m.lintelLook);
    }
  }
  return blocked;
}
void shell(Building& b, double A, double B, int courses, const std::vector<Opening>& openings, const Masonry& m) {
  double t = m.unit.depth;
  auto walls = shellWalls(A, B, t);
  for (int course = 0; course < courses; ++course)
    for (int face = 0; face < 4; ++face) {
      bool alongX = face < 2, through = alongX == (course % 2 == 0);
      double half = alongX ? A : B, lo = through ? -half : -(half - t - kJoint);
      auto blocked = openingsIn(b, walls[face], openings, face, course, m);
      layAround(b, walls[face], lo, -lo, courseBottom(course, m.unit.height), m.unit, m.unit.length, blocked);
    }
}

// ------------------------------------------------------------------ 1. brick cottage
const Masonry kBrickwork{{.45, .22, .16, .15, kBrick, "brick"}, .3, true, kWood, "timber"};

Building crowStepCottage(int variant) {
  Building b;
  const Masonry& m = kBrickwork;
  const double t = m.unit.depth, pitch = rad(variant == 2 ? 50 : 45);
  const double A = 3.2, B = variant == 2 ? 4.46 : 4.0;  // depth 6.4 m, length 8.0 (8.9) m
  const int courses = 18, side = variant == 1 ? -1 : 1;  // variant 1: mirrored
  std::vector<Opening> openings = {{3, -1.9 * side, 1.0, -1, 13},  // front door
                                   {3, .4 * side, 1.0, 5, 13},     // front windows
                                   {3, 2.5 * side, 1.0, 5, 13},
                                   {0, 0, .5, 20, 24},  // a small window in each gable
                                   {1, 0, .5, 20, 24}};
  if (variant == 0) openings.push_back({2, 0, 1.0, 5, 13});  // back: one window, or two
  else for (double y : {-1.6, 1.6}) openings.push_back({2, y, 1.0, 5, 13});
  shell(b, A, B, courses, openings, m);

  // Roof: boards on two purlins per side; the purlins span from gable to gable (their end faces
  // bonded to the gables' inner faces), the boards stop 3 cm short of the gables. So the roof
  // stands on the purlins' bearings in the gables, and falls when a gable loses them.
  double eaves = courseBottom(courses, .16) + kSlop;  // top of the walls
  Roof roof{pitch, 0, .07, .3};
  roof.ridge = eaves + .01 + roof.thick / std::cos(pitch) + A * std::tan(pitch);
  double inner = B - t - kRoofGap, slope = (A + .3) / std::cos(pitch);
  double lip = roofStrips(b, roof, A + .3, {{-(B - t - .03), B - t - .03}});
  for (int s : {-1, 1})
    for (double f : {.3, .72}) purlin(b, roof, s, f * slope, .2, .25, -inner, inner);

  // Crow-stepped gables: rows of three courses, each stepping in so that the roof meets the
  // riser of the step above at least 6 cm below its top; the top row clears the ridge lip.
  auto walls = shellWalls(A, B, t);
  int course = courses;
  auto gableCourse = [&](double half) {
    double first = course % 2 == 0 ? .45 : .22;
    for (int face : {0, 1}) {
      auto blocked = openingsIn(b, walls[face], openings, face, course, m);
      layAround(b, walls[face], -half, half, courseBottom(course, .16), m.unit, first, blocked);
    }
    ++course;
  };
  const double narrowest = .58, margin = .06;
  for (double half = A;;) {
    for (int k = 0; k < 3; ++k) gableCourse(half);
    double rowTop = courseBottom(course, .16) + kSlop;
    half = (roof.ridge + margin - rowTop) / std::tan(pitch);
    if (half <= narrowest) break;
  }
  while (courseBottom(course, .16) + kSlop < lip + .1) gableCourse(narrowest);

  // Chimney on one gable's top step: 0.91 x 0.45 m, reaching over the roof side.
  int g = variant == 1 ? 0 : 1, out = g == 1 ? 1 : -1;
  for (int k = 0; k < 8; ++k, ++course) {
    double z0 = courseBottom(course, .16), z1 = z0 + .16;
    auto y = [&](double a, double c) { return Interval(out > 0 ? B - c : -B + a, out > 0 ? B - a : -B + c); };
    if (k % 2 == 0) {
      for (double x0 : {-.455, .005})
        for (auto [a, c] : {Interval(0, .22), Interval(.23, .45)}) {
          auto [y0, y1] = y(a, c);
          span(b, {x0, y0, z0}, {x0 + .45, y1, z1}, kBrick, "brick");
        }
    } else {
      auto [y0, y1] = y(0, .45);
      for (int i = 0; i < 4; ++i) span(b, {-.455 + i * .23, y0, z0}, {-.235 + i * .23, y1, z1}, kBrick, "brick");
    }
  }
  return b;
}

// ------------------------------------------------------------------ 2. half-timbered house
Building halfTimberedHouse(int variant) {
  Building b;
  const double T = .28, beam = .28, rail = .18, post = 2.2, pitch = rad(variant == 1 ? 50 : 45);
  const double A = 3.5, B = variant == 2 ? 5.0 : 4.5;  // 7 x 9 (10) m
  auto walls = shellWalls(A, B, T);
  // Bays between posts, per storey and face: S solid (a middle rail), W window, D door.
  bool longer = variant == 2;
  std::string bays[2][4] = {
      {"SSWSS", "SSWSS", longer ? "SSWSWSS" : "SSWSWS", longer ? "SWSDSWS" : "SWDSWS"},
      {"SWSWS", "SWSWS", longer ? "SWSSSWS" : "SWSSWS", longer ? "SWSWSWS" : "SWSWSW"}};
  if (variant == 1)
    for (auto& storey : bays) std::reverse(storey[3].begin(), storey[3].end());  // door on the other side
  const Units infillUnit{.45, .18, .2, .15, kBrick, "plaster"};
  // Brick infill of a panel [a0, a1] x [z0, z1] (timber faces), in rows of about 20 cm.
  auto infill = [&](const Wall& w, double a0, double a1, double z0, double z1) {
    int rows = std::max(1, int(std::lround((z1 - z0) / .2)));
    Units u = infillUnit;
    u.height = (z1 - z0 - .004 + rows * kSlop) / rows;
    for (int k = 0; k < rows; ++k) lay(b, w, a0, a1, z0 - kSlop + k * (u.height - kSlop), u, k % 2 ? .22 : .45);
  };
  auto horizontals = [&](double z0, double z1) {  // sill beams or head beams at the four faces
    for (int face = 0; face < 4; ++face) {
      double half = face < 2 ? A - T - kGap : B;
      wallBox(b, walls[face], -half, half, z0, z1, T, kWood, "timber");
    }
  };
  double z = 0;
  for (int storey = 0; storey < 2; ++storey) {
    double s0 = z - kSlop, s1 = s0 + beam;  // sill beams
    horizontals(s0, s1);
    double p0 = s1 - kSlop, p1 = p0 + post;  // posts and panels
    for (int sx : {-1, 1})
      for (int sy : {-1, 1})
        span(b, {sx * (A - T / 2) - T / 2, sy * (B - T / 2) - T / 2, p0}, {sx * (A - T / 2) + T / 2, sy * (B - T / 2) + T / 2, p1},
             kWood, "timber");
    double h0 = p1 - kSlop, h1 = h0 + beam;  // head beams
    for (int face = 0; face < 4; ++face) {
      const Wall& w = walls[face];
      const std::string& pattern = bays[storey][face];
      int n = int(pattern.size());
      double half = (face < 2 ? A : B) - T / 2, step = 2 * half / n;
      for (int i = 0; i < n; ++i) {
        double q = -half + i * step;
        if (i > 0) wallBox(b, w, q - T / 2, q + T / 2, p0, p1, T, kWood, "timber");
        double a0 = q + T / 2 + kGap, a1 = q + step - T / 2 - kGap, mid = (a0 + a1) / 2;
        auto railAt = [&](double r0) { wallBox(b, w, a0, a1, r0, r0 + rail, T, kWood, "timber"); };
        if (pattern[i] == 'S') {
          double r0 = p1 - kSlop - .95 - rail;  // middle rail
          infill(w, a0, a1, s1, r0);
          railAt(r0);
          infill(w, a0, a1, r0 + rail, h0);
        } else if (pattern[i] == 'W') {
          double sill = s1 + .72, head = s1 + 1.85;
          infill(w, a0, a1, s1, sill);
          railAt(sill);
          railAt(head);
          infill(w, a0, a1, head + rail, h0);
          b.sills.push_back({w.at(mid, w.line, sill + rail + kFruit + .002), w.outward()});
        }  // D: a door up to the head beam
      }
    }
    horizontals(h0, h1);
    if (storey == 0) {  // first floor: joists between the long walls' head beams, planks on them
      double x = A - T - kGap;
      for (int i = 0; i <= 2 * int(B / 1.2); ++i) {
        double y = (i - int(B / 1.2)) * 1.2;
        if (std::abs(y) + .1 < B - T - .1) span(b, {-x, y - .1, h0}, {x, y + .1, h1}, kWood, "timber");
      }
      double y = B - T - kGap;
      int planks = int(std::round(2 * x / .41));
      double w = 2 * x / planks;
      for (int i = 0; i < planks; ++i)
        for (auto [y0, y1] : {Interval(-y, -kGap), Interval(kGap, y)})
          span(b, {-x + i * w + kGap, y0, h1 - kSlop}, {-x + (i + 1) * w - kGap, y1, h1 - kSlop + .05}, kWood, "timber");
    }
    z = h1;
  }

  // Roof: strips between the gable boards; the boards stand on the gables' top plates, their
  // stepped tops hidden behind bargeboards lapped on their outer faces.
  double eaves = z;
  Roof roof{pitch, 0, .06, .3};
  roof.ridge = eaves + .01 + roof.thick / std::cos(pitch) + A * std::tan(pitch);
  const double board = .06, inner = B - board - kRoofGap, eave = A + .35;
  roofStrips(b, roof, eave, {{-inner, inner}});
  const double bargeWidth = .25, bargeThick = .04;
  double u0 = ((bargeWidth - .02) * std::sin(pitch) + .003) / std::cos(pitch);
  for (int out : {-1, 1}) {
    double y0 = out * (B - board), y1 = out * B;
    if (y0 > y1) std::swap(y0, y1);
    // Boards: one narrow in the middle (it carries the finial), then 0.29 m boards outwards.
    auto boardAt = [&](double x0, double x1) {
      double outer = std::max(std::abs(x0), std::abs(x1));
      span(b, {x0, y0, eaves - kSlop}, {x1, y1, roof.top(outer)}, kWood, "timber");
    };
    boardAt(-.05, .05);
    for (int s : {-1, 1}) {
      double x = .06;
      while (x < A - 1e-9) {
        double x1 = A - (x + .29) < .12 ? A : x + .29;
        boardAt(s > 0 ? x : -x1, s > 0 ? x1 : -x);
        x = x1 + kJoint;
      }
      // Bargeboard, its top 2 cm above the roof surface.
      double u1 = eave / std::cos(pitch);
      double b0 = out * (B + .002), b1 = out * (B + .002 + bargeThick);
      slab(b, roof, s, u0, u1, -.02, -.02 + bargeWidth, std::min(b0, b1), std::max(b0, b1), kWood, "timber");
    }
    // Finial post in the notch between the bargeboards.
    Vec3 corner = roof.point(1, u0, bargeWidth - .02, 0);
    double bottom = corner.z() + (.06 - corner.x()) / std::tan(pitch) + .003;
    double finial = roof.ridge + .45, f0 = out * (B + .002), f1 = out * (B + .002 + bargeThick);
    span(b, {-.06, std::min(f0, f1), bottom}, {.06, std::max(f0, f1), finial}, kWood, "timber");
  }
  return b;
}

// ------------------------------------------------------------------ 3. stone hut
const Masonry kAshlar{{.9, .45, .45, .3, kStone, "stone"}, .35, false, kStone, "slab"};

Building stoneHut(int variant) {
  Building b;
  const Masonry& m = kAshlar;
  const double t = m.unit.depth, A = variant == 2 ? 3.2 : 2.75;  // 5.5 (6.4) m square
  const int courses = 5, side = variant == 1 ? -1 : 1;
  std::vector<Opening> openings = {{3, .7 * side, .9, -1, 4}};  // door, stone lintel
  if (variant == 2) openings.push_back({2, 0, .45, 1, 3});      // a small window: back,
  else openings.push_back({side > 0 ? 1 : 0, .2, .45, 1, 3});   // or a side wall
  shell(b, A, A, courses, openings, m);
  // Corbelled roof: rings of 20 cm slabs, each stepping 0.3 m inward, then a cap.
  const double thick = .2, step = .3, depth = t + step;
  double bottom = courseBottom(courses, m.unit.height);
  int ring = 0;
  for (double outer = A; outer - depth > .45; outer -= step, ++ring) {
    Units slabUnit{1.0, depth, thick, .3, kStone, "slab"};
    auto walls = shellWalls(outer, outer, depth);
    for (int face = 0; face < 4; ++face) {
      bool alongX = face < 2, through = alongX == (ring % 2 == 0);
      double lo = through ? -outer : -(outer - depth - kJoint);
      lay(b, walls[face], lo, -lo, bottom, slabUnit, 1.0);
    }
    bottom += thick - kSlop;
  }
  double hole = A - ring * step - depth + step, cap = hole + .3;  // inner half of the last ring
  for (int s : {-1, 1})
    span(b, {-cap, s > 0 ? kJoint / 2 : -cap, bottom}, {cap, s > 0 ? cap : -kJoint / 2, bottom + .25}, kStone, "slab");
  return b;
}

// ------------------------------------------------------------------ 4. short tower
Building shortTower(int sections) {
  Building b;
  TowerTown::Tower t{0, 0, 0, 0, sections, 4. * sections + 3};
  TowerTown::Parts parts = TowerTown::build(t);
  for (const auto& p : parts.bricks) add(b, p.centre, p.size, kBrick, "brick", p.rotation);
  for (const auto& p : parts.timber) add(b, p.centre, p.size, kWood, "timber", p.rotation);
  const double sillTop = -1e-4 + 7 * (.16 - 1e-4) + .16;  // TowerTown: course 7 is the sill
  for (int section = 0; section < sections; ++section)
    for (Vec3 out : {Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0)})
      b.sills.push_back({4.89 * out + Vec3(0, 0, 4. * section + sillTop + kFruit + .002), out});
  return b;
}

// ------------------------------------------------------------------ tables (stall, market hall)
// Two rails along y between the legs at x = cx -/+ hx (legs `leg` square at y = cy -/+ hy) and
// planks along x on them, top at `top`. `between`: the legs go on up (a stall), so the planks stay
// between them; otherwise the legs end under the planks.
void tableTop(Building& b, double cx, double cy, double hx, double hy, double leg, double top, bool between) {
  double r1 = top - .04 + kSlop, r0 = r1 - .08, y = hy - leg / 2 - kGap;
  for (int s : {-1, 1}) span(b, {cx + s * hx - .03, cy - y, r0}, {cx + s * hx + .03, cy + y, r1}, kWood, "timber");
  double py = between ? y : hy + leg / 2;
  int planks = std::max(2, int(std::round(2 * py / .3)));
  double w = 2 * py / planks;
  for (int i = 0; i < planks; ++i)
    span(b, {cx - hx - .08, cy - py + i * w + kGap, r1 - kSlop}, {cx + hx + .08, cy - py + (i + 1) * w - kGap, r1 - kSlop + .04},
         kWood, "timber");
  for (double f : {-.5, 0., .5}) b.sills.push_back({{cx + .4 * hx, cy + f * py, top + kFruit + .002}, {1, 0, 0}});
}
void trestleTable(Building& b, double cx, double cy) {
  const double hx = .45, hy = 1.1, leg = .08, top = .9;
  double legTop = top - .04;  // the planks rest on the legs and the rails
  for (int sx : {-1, 1})
    for (int sy : {-1, 1})
      span(b, {cx + sx * hx - leg / 2, cy + sy * hy - leg / 2, -kSlop}, {cx + sx * hx + leg / 2, cy + sy * hy + leg / 2, legTop},
           kWood, "timber");
  tableTop(b, cx, cy, hx, hy, leg, top, false);
}

// ------------------------------------------------------------------ 5. market hall
Building marketHall() {
  Building b;
  const double px = 3.85, pier = .6, block = .5, pitch = rad(35);
  const double trusses[4] = {-5.7, -1.9, 1.9, 5.7};
  double top = 0;
  for (int sx : {-1, 1})
    for (double y : trusses) {
      for (int k = 0; k < 6; ++k) {
        double z0 = courseBottom(k, block);
        span(b, {sx * px - pier / 2, y - pier / 2, z0}, {sx * px + pier / 2, y + pier / 2, z0 + block}, kStone, "stone");
      }
      top = courseBottom(6, block) + kSlop;
    }
  // Wall plates on the piers (joints over the inner piers), tie beams across on the plates.
  double plate0 = top - kSlop, plate1 = plate0 + .3;
  for (int sx : {-1, 1})
    for (Interval y : {Interval(-6.2, -1.9 - kGap), Interval(-1.9 + kGap, 1.9 - kGap), Interval(1.9 + kGap, 6.2)})
      span(b, {sx * px - .15, y.first, plate0}, {sx * px + .15, y.second, plate1}, kWood, "timber");
  double tie0 = plate1 - kSlop, tie1 = tie0 + .3;
  for (double y : trusses) span(b, {-4.4, y - .15, tie0}, {4.4, y + .15, tie1}, kWood, "timber");
  // Roof on purlins; each purlin spans a bay between two truss posts, against their faces.
  Roof roof{pitch, 0, .06, .3};
  roof.ridge = tie1 + .01 + roof.thick / std::cos(pitch) + 4.4 * std::tan(pitch);
  const double purlinX[4] = {.35, 1.5, 2.7, 3.85}, postHalf = .1;
  for (int s : {-1, 1})
    for (double x : purlinX) {
      double u = x / std::cos(pitch);
      for (double y : trusses) {
        double postTop = roof.underside(x + postHalf) - .004;
        span(b, {s * x - postHalf, y - postHalf, tie1 - kSlop}, {s * x + postHalf, y + postHalf, postTop}, kWood, "timber");
      }
      for (int k = 0; k < 3; ++k)
        purlin(b, roof, s, u, .2, .2, trusses[k] + postHalf + kGap, trusses[k + 1] - postHalf - kGap);
    }
  roofStrips(b, roof, 4.85, {{-6.3, -1.9 - kRoofGap / 2}, {-1.9 + kRoofGap / 2, 1.9 - kRoofGap / 2}, {1.9 + kRoofGap / 2, 6.3}});
  trestleTable(b, 0, -3.8);
  trestleTable(b, 0, 3.8);
  return b;
}

// ------------------------------------------------------------------ 6. props
Building well() {
  Building b;
  const double half = 1.0, t = .3;
  Masonry ring{{.95, t, .3, .3, kStone, "stone"}, 0, false, kStone, "stone"};
  shell(b, half, half, 3, {}, ring);
  double rim = courseBottom(3, .3) + kSlop;
  const double p = .16, postTop = 2.2;
  for (int s : {-1, 1})
    span(b, {-p / 2, s * (half - t / 2) - p / 2, rim - kSlop}, {p / 2, s * (half - t / 2) + p / 2, postTop}, kWood, "timber");
  double beam1 = postTop - kSlop + p;
  span(b, {-p / 2, -1.05, postTop - kSlop}, {p / 2, 1.05, beam1}, kWood, "timber");
  // Small roof: strips between two gable boards standing on the crossbeam's ends.
  Roof roof{rad(35), 0, .04, .22};
  roof.ridge = beam1 + .45;  // the strips rest on the gable boards only
  const double gable = .3, board = .04, inner = 1.05 - board - kRoofGap;
  for (int s : {-1, 1})
    span(b, {-gable, s > 0 ? 1.05 - board : -1.05, beam1 - kSlop}, {gable, s > 0 ? 1.05 : -1.05 + board, roof.top(gable)}, kWood,
         "timber");
  roofStrips(b, roof, .7, {{-inner, inner}});
  return b;
}

Building marketStall() {
  Building b;
  const double hx = .8, hy = 1.4, leg = .1, slope = rad(12);
  // Canopy: sloping down to the front (+x), a roof side s = +1 whose "ridge" is behind the stall.
  // Its frame is shifted by `back` along x (the slope starts there, at height 2.45 m).
  const double back = -hx - .35;
  Roof canopy{slope, 2.45, .03, .3};
  auto u = [&](double x) { return (x - back) / std::cos(slope); };
  auto under = [&](double x) { return canopy.underside(x - back); };
  for (int sx : {-1, 1})
    for (int sy : {-1, 1}) {
      double x = sx * hx, postTop = under(x + leg / 2) - .004;
      span(b, {x - leg / 2, sy * hy - leg / 2, -kSlop}, {x + leg / 2, sy * hy + leg / 2, postTop}, kWood, "timber");
    }
  tableTop(b, 0, 0, hx, hy, leg, .9, true);
  // Rails under the canopy between the posts (end faces against them), planks along the slope.
  double y = hy - leg / 2 - kGap;
  auto place = [&](double u0, double u1, double d0, double d1, double y0, double y1, const char* look) {
    Vec3 c = canopy.point(1, (u0 + u1) / 2, (d0 + d1) / 2, (y0 + y1) / 2) + Vec3(back, 0, 0);
    add(b, c, Vec3(u1 - u0, y1 - y0, d1 - d0), kWood, look, Vec3(0, slope, 0));
  };
  for (int sx : {-1, 1}) place(u(sx * hx) - .05, u(sx * hx) + .05, canopy.thick - kSlop, canopy.thick - kSlop + .08, -y, y, "timber");
  const int planks = 10;
  double w = 2 * (hy + .1) / planks;
  for (int i = 0; i < planks; ++i)
    place(u(-hx - .25), u(hx + .3), 0, canopy.thick, -hy - .1 + i * w + kRoofGap / 2, -hy - .1 + (i + 1) * w - kRoofGap / 2, "roof");
  return b;
}

Building footBridge(double spanLength) {
  Building b;
  double L = spanLength > 0 ? std::clamp(spanLength, 8., 14.) : 10.;
  const double width = 2.2, block = .5, bearing = .5;
  // Abutments: two courses of stone blocks; the lower course is the (fixed) footing.
  for (int s : {-1, 1}) {
    double x0 = s * L / 2, x1 = s * (L / 2 + 1.2);
    if (x0 > x1) std::swap(x0, x1);
    for (int k = 0; k < 2; ++k) {
      double z0 = courseBottom(k, block);
      std::vector<double> cuts = k == 0 ? std::vector<double>{-1.3, 0, 1.3} : std::vector<double>{-1.3, -.45, .45, 1.3};
      for (size_t i = 0; i + 1 < cuts.size(); ++i)
        span(b, {x0, cuts[i] + (i ? kJoint / 2 : 0), z0}, {x1, cuts[i + 1] - (i + 2 < cuts.size() ? kJoint / 2 : 0), z0 + block},
             kStone, "stone", k == 0);
    }
  }
  double g0 = courseBottom(2, block), g1 = g0 + .4, half = L / 2 + bearing;
  for (double y : {-.8, 0., .8}) span(b, {-half, y - .125, g0}, {half, y + .125, g1}, kWood, "timber");
  int planks = int(std::round(2 * half / .26));
  double w = 2 * half / planks, d1 = g1 - kSlop + .06;
  for (int i = 0; i < planks; ++i)
    span(b, {-half + i * w + kGap, -width / 2, g1 - kSlop}, {-half + (i + 1) * w - kGap, width / 2, d1}, kWood, "timber");
  // Handrails: posts on the deck's edges, rails on the posts (joints over the posts).
  int posts = int(std::round(2 * half / 2.)) + 1;
  double gapX = (2 * half - .1) / (posts - 1), rail0 = d1 - kSlop + 1.0;
  for (int s : {-1, 1}) {
    double y = s * (width / 2 - .06);
    for (int i = 0; i < posts; ++i) {
      double x = -half + .05 + i * gapX;
      span(b, {x - .05, y - .05, d1 - kSlop}, {x + .05, y + .05, rail0}, kWood, "timber");
      if (i + 1 < posts)
        span(b, {x + (i ? kGap : -.05), y - .04, rail0 - kSlop}, {x + gapX - (i + 2 < posts ? kGap : -.05), y + .04, rail0 - kSlop + .1},
             kWood, "timber");
    }
  }
  return b;
}

Building fence(double length) {
  Building b;
  double L = length > 0 ? length : 8.;
  int bays = std::max(1, int(std::round(L / 2)));
  const double p = .12;
  for (int i = 0; i <= bays; ++i) {
    double y = -L / 2 + i * L / bays;
    span(b, {-p / 2, y - p / 2, -kSlop}, {p / 2, y + p / 2, .3}, kWood, "timber", true);  // footing
    span(b, {-p / 2, y - p / 2, .3 - kSlop}, {p / 2, y + p / 2, 1.2}, kWood, "timber");
    if (i < bays)
      for (double z : {.45, .95})
        span(b, {-.03, y + p / 2 + kGap, z}, {.03, y + L / bays - p / 2 - kGap, z + .1}, kWood, "timber");
  }
  return b;
}

Building lampPost() {
  Building b;
  span(b, {-.2, -.2, -kSlop}, {.2, .2, .3}, kStone, "stone", true);  // footing
  span(b, {-.08, -.08, .3 - kSlop}, {.08, .08, 3.0}, kWood, "timber");
  span(b, {.08 + kGap, -.04, 2.75}, {.75, .04, 2.85}, kWood, "timber");      // arm
  span(b, {.6 - .11, -.11, 2.75 - kGap - .32}, {.6 + .11, .11, 2.75 - kGap}, kWood, "lantern");
  return b;
}

// Footprint half extents and height from the parts' corners.
void measure(Building& b) {
  b.halfX = b.halfY = b.height = 0;
  for (const Part& p : b.parts) {
    Eigen::Matrix3d R = (Eigen::AngleAxisd(p.rotation.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(p.rotation.y(), Vec3::UnitY()) *
                         Eigen::AngleAxisd(p.rotation.x(), Vec3::UnitX())).toRotationMatrix();
    Vec3 extent = R.cwiseAbs() * p.size / 2;
    b.halfX = std::max(b.halfX, std::abs(p.centre.x()) + extent.x());
    b.halfY = std::max(b.halfY, std::abs(p.centre.y()) + extent.y());
    b.height = std::max(b.height, p.centre.z() + extent.z());
  }
}

constexpr std::pair<Village::Kind, const char*> kNames[] = {
    {Village::Kind::CrowStepCottage, "crow_step_cottage"}, {Village::Kind::HalfTimberedHouse, "half_timbered_house"},
    {Village::Kind::StoneHut, "stone_hut"},                {Village::Kind::ShortTower, "short_tower"},
    {Village::Kind::MarketHall, "market_hall"},            {Village::Kind::Well, "well"},
    {Village::Kind::MarketStall, "market_stall"},          {Village::Kind::FootBridge, "foot_bridge"},
    {Village::Kind::Fence, "fence"},                       {Village::Kind::LampPost, "lamp_post"}};
}  // namespace

Village::Building Village::make(Kind kind, int variant, double parameter) {
  if (variant < 0 || variant > 2) throw std::invalid_argument("Village: variant must be 0, 1 or 2");
  Building b;
  switch (kind) {
    case Kind::CrowStepCottage: b = crowStepCottage(variant); break;
    case Kind::HalfTimberedHouse: b = halfTimberedHouse(variant); break;
    case Kind::StoneHut: b = stoneHut(variant); break;
    case Kind::ShortTower: b = shortTower(parameter > 0 ? int(std::lround(parameter)) : 1); break;
    case Kind::MarketHall: b = marketHall(); break;
    case Kind::Well: b = well(); break;
    case Kind::MarketStall: b = marketStall(); break;
    case Kind::FootBridge: b = footBridge(parameter); break;
    case Kind::Fence: b = fence(parameter); break;
    case Kind::LampPost: b = lampPost(); break;
  }
  measure(b);
  return b;
}

Village::Kind Village::kind(const std::string& name) {
  for (const auto& [k, n] : kNames)
    if (name == n) return k;
  throw std::runtime_error("Unknown village kind: " + name);
}

std::string Village::name(Kind kind) {
  for (const auto& [k, n] : kNames)
    if (k == kind) return n;
  return "?";
}

bool Village::isHouse(Kind kind) {
  return kind == Kind::CrowStepCottage || kind == Kind::HalfTimberedHouse || kind == Kind::StoneHut ||
         kind == Kind::ShortTower || kind == Kind::MarketHall;
}

const char* Village::materialName(int material) {
  return material == Brick ? "village_brick" : material == Wood ? "village_wood" : "village_stone";
}

namespace {
RigidMaterial villageMaterial(int material) {
  RigidMaterial m;
  if (material == Village::Brick) m.density = 1900, m.friction = .6, m.static_friction = .8, m.restitution = .05;
  if (material == Village::Wood) m.density = 700, m.friction = .4, m.static_friction = .6, m.restitution = .1;
  if (material == Village::Stone) m.density = 2500, m.friction = .6, m.static_friction = .8, m.restitution = .05;
  return m;
}
}  // namespace

std::vector<Body> Village::bodies(const Building& building, const std::string& group, const Vec3& site, double yaw) {
  std::vector<Body> out;
  out.reserve(building.parts.size());
  Eigen::Matrix3d turn = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
  for (size_t k = 0; k < building.parts.size(); ++k) {
    const Part& p = building.parts[k];
    RigidMaterial m = villageMaterial(p.material);
    Body b;
    b.id = group + "-" + p.look + "-" + std::to_string(k);
    b.shape = "box", b.material = materialName(p.material), b.bond_group = group;
    b.position = site + turn * p.centre, b.size = p.size;
    b.rotation = Eigen::AngleAxisd(yaw + p.rotation.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(p.rotation.y(), Vec3::UnitY()) *
                 Eigen::AngleAxisd(p.rotation.x(), Vec3::UnitX());
    b.mass = m.density * p.size.prod();
    b.friction = m.friction, b.static_friction = m.static_friction, b.restitution = m.restitution;
    b.fixed = p.fixed;
    out.push_back(std::move(b));
  }
  return out;
}

void Village::addMaterials(Scene& scene) {
  for (int m : {Brick, Wood, Stone}) scene.materials.try_emplace(materialName(m), villageMaterial(m));
}
}  // namespace fft
