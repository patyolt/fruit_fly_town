#include "fft/model/LakeTerrain.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace fft {
namespace {
// Width is the half-width at the water surface; t increases upstream.
struct River { double ux, uy, width, depth, mouth, speed; };
constexpr River rivers[] = {{-1,0,6,1.6,42,.8},
                            {-.2,.9797958971132712,3,1.1,30,1},
                            {.64,.7683749084919419,3,1.1,33,1},
                            {.76,-.6499230723708769,3,1.1,35,1}};
constexpr double headT = 106.5, lipT = 73.5, poolLevel = .42;
constexpr double lipLevel = poolLevel + 10;
double square(double x) { return x*x; }
double clamp(double x) { return std::clamp(x,0.,1.); }
double smooth(double x) { x=clamp(x); return x*x*(3-2*x); }
double bend(double t) { return 1.5*std::sin((t-42)*.075); }
double bendSlope(double t) { return .1125*std::cos((t-42)*.075); }
Vec3 downstream(const River& a, double t) {
  double slope=bendSlope(t);
  return Vec3(-a.ux+slope*a.uy,-a.uy-slope*a.ux,0).normalized();
}
double riverLevel(const River& a, double t) {
  if (a.ux == -1) return t < lipT ? .03*std::clamp(t-a.mouth,0.,14.)
      : lipLevel+.004*std::min(t-lipT,25.)+.012*std::max(0.,t-lipT-25.);
  // Preserve the small rivers' gentle grades and lake junctions.
  return .033*std::max(0.,t-a.mouth);
}
double hash(double x, double y) {
  double value=std::sin(x*127.1+y*311.7)*43758.5453;
  return value-std::floor(value);
}
// Continuous value noise: no grid-aligned material patches or tile seams.
double noise(double x, double y) {
  double ix=std::floor(x), iy=std::floor(y), u=smooth(x-ix), v=smooth(y-iy);
  double a=hash(ix,iy)*(1-u)+hash(ix+1,iy)*u;
  double b=hash(ix,iy+1)*(1-u)+hash(ix+1,iy+1)*u;
  return 2*(a*(1-v)+b*v)-1;
}
double rugged(double x, double y) {
  return noise(x*.055,y*.055)+.48*noise(x*.13+17,y*.13-9)
       +.22*noise(x*.29-31,y*.29+5)+.09*noise(x*.58,y*.58);
}
double uplandHeight(double x, double y, bool continueSlope=true) {
  double r=std::hypot(x,y), angle=std::atan2(y,x);
  // Carry the broad slope to the boundary without new radial noise peaks.
  // Angular relief remains, so this does not create a raised rim or flat ring.
  if (continueSlope && r > 107) { x*=107/r; y*=107/r; }
  constexpr double pi=3.14159265358979323846;
  constexpr double rim[] = {5,11,16,28,27,4,3.5,10,5};
  double sector=(angle < 0 ? angle+2*pi : angle)*4/pi;
  int k=std::min(7,int(sector));
  double rimHeight=rim[k]+(rim[k+1]-rim[k])*smooth(sector-k);
  double rise=smooth((r-34)/76);
  double western=smooth((-x-15)/45)*smooth((y+38)/35);
  // Broad uplands with broken ledges and shallow gullies; the southern meadow
  // retains its smooth profile. The compass heights anchor the outer slopes.
  double relief=rise+western*.15*std::sin(3.5*rise)*smooth((r-48)/25);
  double h=.55+(rimHeight-.55)*relief;
  h+=western*smooth((r-42)/30)*(2.4*rugged(x,y)
       -.8*square(1-std::abs(noise(x*.09+8,y*.09-6))));
  h+=.12*noise(x*.07,y*.07)*rise;
  return h;
}
double lakeEllipse(double x, double y) {
  double angle=std::atan2(y,x);
  return std::hypot(x/40,y/28)*
         (1+.018*std::sin(3*angle)+.012*std::cos(5*angle));
}
// A broad clearing between the outlet and south shore. Rounded, slightly
// uneven edges enclose a 60 x 40 m core (x=-65..-5, y=-70..-30).
// The short shore bank and outer slopes absorb the grade; the rim is untouched.
double meadowWeight(double x, double y) {
  double outline=std::pow(square(square((x+35)/44))+
                          square(square((y+50)/28)),.25);
  outline+=.018*std::sin(x*.11+y*.08)*std::sin(y*.13);
  double clearing=1-smooth((outline-1)/.22);
  double shore=(lakeEllipse(x,y)-1)*28;
  return clearing*smooth((shore-.5)/1.)*
         (1-smooth((std::hypot(x,y)-96)/4));
}
// Height relative to the waterline, shared by the upper channels and outlet.
double channelBed(double distance, double halfWidth, double depth) {
  if (distance < halfWidth)
    return -depth*(1-smooth((distance-halfWidth+.5)/.5));
  double beyond=distance-halfWidth;
  double rise=std::max(0.,beyond-8);
  return .35*smooth(beyond/.9)+.5*smooth((beyond-.9)/7.1)
       +.36*(rise-3*(1-std::exp(-rise/3)));
}
LakeTerrain::Sample terrainSample(double x, double y) {
  using Cover=LakeTerrain::Cover;
  constexpr Cover Grass=LakeTerrain::Grass, Mud=LakeTerrain::Mud,
                  Moss=LakeTerrain::Moss, Rock=LakeTerrain::Rock;
  double r=std::hypot(x,y);
  if (r > LakeTerrain::radius) {
    double scale=LakeTerrain::radius/r;
    x*=scale; y*=scale; r=LakeTerrain::radius;
  }
  double hills=uplandHeight(x,y);
  LakeTerrain::Sample s{hills,hills,Vec3::Zero(),Grass};
  double ellipse=lakeEllipse(x,y);
  // 7 m bowl: the power 2.4 gives a mean depth near 3.8 m, leaving
  // room in the particle budget for the rivers, plunge pool and drain pit.
  double lakeBed=7*(std::pow(ellipse,2.4)-1);
  // Flat floor -10 m out to r=4.3 (fits a 6 x 6 m box); sloped sides
  // meet the undisturbed bowl at r=6.5, whose bed varies with azimuth.
  if (r < 6.5) lakeBed=-10+(lakeBed+10)*smooth((r-4.3)/2.2);
  auto carve = [&](double bed, double level, const Vec3& velocity, bool rock=false) {
    if (bed >= s.bed) return;
    s.bed=bed;
    s.surface=std::max(bed,level);
    s.velocity=bed < level ? velocity : Vec3::Zero();
    s.cover=rock ? Rock : bed < level+.04 ? Mud : bed < level+1.3 ? Moss : Grass;
  };
  carve(lakeBed,0,Vec3::Zero());

  // Radial distance to the irregular lake shore is conservative: the nearest
  // shore can only be closer. Keep material extent independent of bank height.
  double waterClearance=ellipse > 0 ? std::max(0.,r*(ellipse-1)/ellipse) : 0;
  double bankClearance=100;
  for (const River& a : rivers) {
    double t=x*a.ux+y*a.uy;
    if (t < a.mouth-7) continue;
    double lateral=-x*a.uy+y*a.ux-bend(t);
    double level=riverLevel(a,t), halfWidth=a.width, depth=a.depth;
    Vec3 velocity=downstream(a,t)*a.speed;
    if (a.ux == -1 && t < lipT) {
      // Preserve the sheer waterfall, plunge pool and eight-metre outlet.
      double q=square((t-65)/9)+square(lateral/7);
      carve(poolLevel-2.5+2.5*square(q),poolLevel,velocity);
      double poolRadius=std::sqrt(q);
      double poolDistance=poolRadius > 0 ? std::max(0.,(poolRadius-1)*
          std::hypot(t-65,lateral)/poolRadius) : 0;
      waterClearance=std::min(waterClearance,poolDistance);
      halfWidth=4;
      depth=1.25;
      double end=2*square(std::max(0.,t-58));
      carve(level+channelBed(std::abs(lateral),halfWidth,depth)+end,level,velocity);
      double beyond=std::max(0.,std::abs(lateral)-halfWidth);
      waterClearance=std::min(waterClearance,std::hypot(beyond,std::max(0.,t-58)));
      bankClearance=std::min(bankClearance,beyond);
      if (t > lipT-LakeTerrain::cell && std::abs(lateral) < a.width+.5) s.cover=Rock;
      continue;
    }
    // A slightly wider calm reach, narrowing back to the original 12 m lip.
    if (a.ux == -1) halfWidth+=.9*smooth((t-lipT)/5)*
                                              (1-smooth((t-lipT-20)/10));
    double d=std::abs(lateral), beyond=std::max(0.,d-halfWidth);
    // Flat inlet cross-section, rounded 35 cm bank and eight-metre
    // floodplain (<90 cm above water), then a 20-degree valley side.
    double bed=level+channelBed(d,halfWidth,depth);
    bool lip=a.ux == -1 && t < lipT+2;
    if (lip && d < halfWidth) {
      // Buried, offset boulders make an uneven overflow sill without
      // periodic teeth or sharp peaks at this heightfield resolution.
      constexpr double stones[][4]={{-5.1,.15,.55,1.1},{-2.7,.55,.7,1.3},
                                    {-.1,.25,.5,1.0},{2.2,.65,.65,1.2},
                                    {5.0,.1,.6,1.4}};
      double sill=0;
      for (const auto& stone : stones)
        sill=std::max(sill,stone[2]*std::exp(-square((t-lipT-stone[1])/.85)
                                           -square((lateral-stone[0])/stone[3])));
      bed+=sill;
    }
    // The source emerges at the foot of a rocky outcrop immediately behind
    // the inlet. Blend the entire valley into the uncut rim by r=109.5;
    // unlike a fixed height addition this also closes the low SE source.
    double closure=smooth((r-107)/2.5);
    // Preserve the buried source closure when removing the upland crest.
    double sourceHills=hills;
    if (closure > 0) sourceHills=std::max(hills,uplandHeight(x,y,false)+
        smooth((r-100)/9)*(.6+.6*noise(x*.23,y*.23)));
    bed=bed*(1-closure)+std::max(sourceHills,level+2.5)*closure;
    // Centimetre-scale irregularities break up the otherwise uniform shelf.
    bed+=.045*noise(x*.31+7,y*.31-13)*smooth(beyond/.9)*
                                                (1-smooth((beyond-6)/3))*(1-closure);
    carve(bed,level,velocity,lip);
    waterClearance=std::min(waterClearance,
        std::hypot(beyond,std::max(0.,t-headT)));
    bankClearance=std::min(bankClearance,beyond);
  }

  if (s.bed >= s.surface) {
    double clearing=meadowWeight(x,y);
    s.bed+=(1.-s.bed)*clearing;
    if (clearing == 1) s.cover=Grass;
    bool meadow=y < -22 && x < 25 && r < 100;
    bool bank=s.cover == Moss;
    int ix=int(std::floor(x/7)), iy=int(std::floor(y/7));
    double bump=0;
    for (int j=iy-1;j<=iy+1;++j) for (int i=ix-1;i<=ix+1;++i) {
      double f=hash(i,j), g=hash(i+43,j-17);
      double cluster=.5+.5*noise(i*.37,j*.37);
      double threshold=meadow ? .998 : bank ? .57 : r > 88 ? .32+.3*cluster : .83;
      if (f < threshold) continue;
      double dx=x-(i*7+1+5*g), dy=y-(j*7+1+5*hash(i-19,j+9));
      double along=dx*std::cos(19*f)+dy*std::sin(19*f);
      double across=dy*std::cos(19*f)-dx*std::sin(19*f);
      // Buried, broad, rounded stones: small pebbles through 3-4 m boulders.
      double size=.2+1.8*square(g);
      double q=square(along/size)+square(across/(size*(.55+.4*f)));
      if (q < 1) {
        double shape=1+.13*noise(x*.8+19,y*.8-7);
        bump=std::max(bump,(.1+.9*size)*square(1-q)*shape);
      }
    }
    // Keep the wet bank softly rounded even where a cluster meets it.
    // Retain stones at the source banks through the collision cells beside
    // seeded water; fade the outer upland stones into the continuing slope.
    double sourceBank=(1-smooth(bankClearance/.75))*(1-smooth((r-107.8)/.5));
    bump*=(.04+.96*smooth((bankClearance-1.5)/5))*(1-clearing)*
          (1-smooth((r-100)/7)*(1-sourceBank));
    if (bump > .04) s.cover=Rock;
    s.bed+=bump;
    s.surface=s.bed;
    s.velocity=Vec3::Zero();
    if (s.cover != Rock && clearing < 1) {
      double bankWidth=2.7+.6*noise(x*.19+4,y*.19-12);
      bool damp=waterClearance < 3.8 && s.bed < 1.3 &&
                noise(x*.27-3,y*.27+11) > .55;
      s.cover=waterClearance < bankWidth || damp ? Moss : Grass;
    }
  }
  return s;
}
}
LakeTerrain::Sample LakeTerrain::sample(double x, double y) {
  Sample s=terrainSample(x,y);
  if (meadowWeight(x,y) == 1 && s.bed == s.surface) {
    s.cover=Grass;
    return s;
  }
  if (s.bed == s.surface && s.cover != Rock && std::hypot(x,y) <= radius) {
    double dx=(terrainSample(x+.5,y).bed-terrainSample(x-.5,y).bed);
    double dy=(terrainSample(x,y+.5).bed-terrainSample(x,y-.5).bed);
    double slope=std::hypot(dx,dy);
    double boundary=noise(x*.17+21,y*.17-8);
    if (slope > .48+.13*boundary) s.cover=Rock;
  }
  return s;
}

const std::vector<float>& LakeTerrain::heights() {
  static const auto grid = [] {
    std::vector<float> result;
    for (int j=0;j<width;++j)
      for (int i=0;i<width;++i) result.push_back(float(terrainSample(i*cell-radius,j*cell-radius).bed));
    return result;
  }();
  return grid;
}

std::vector<Fountain> LakeTerrain::inlets() {
  std::vector<Fountain> out;
  for (const River& a : rivers) {
    double x=headT*a.ux-bend(headT)*a.uy, y=headT*a.uy+bend(headT)*a.ux;
    Fountain f;
    f.nozzle=Vec3(x,y,riverLevel(a,headT)-a.depth/2);
    f.direction=downstream(a,headT);
    f.radius=a.depth/2-.1;
    f.halfWidth=a.width-.5;
    f.speed=a.speed;
    out.push_back(f);
  }
  return out;
}

void LakeTerrain::seed(FluidSolver& solver) {
  double spacing = solver.particleSpacing();
  for (double y=-radius+spacing/2;y<radius;y+=spacing)
    for (double x=-radius+spacing/2;x<radius;x+=spacing) {
      Sample s = terrainSample(x,y);
      if (s.bed >= s.surface) continue;
      // Start above the actual collision triangle, including the normal offset
      // on a slope. Starting inside the lip would impart a spurious impulse.
      double gx=(x+radius)/cell, gy=(y+radius)/cell;
      int i=int(gx), j=int(gy);
      const float* row=heights().data()+j*width+i;
      double u=gx-i, v=gy-j;
      double dx=u>=v ? row[1]-row[0] : row[width+1]-row[width];
      double dy=u>=v ? row[width+1]-row[1] : row[width]-row[0];
      double floor=row[0]+u*dx+v*dy;
      double clearance=.5*spacing*std::sqrt(1+(dx*dx+dy*dy)/(cell*cell));
      for (double z=floor+clearance;z<s.surface;z+=spacing) solver.addParticle({x,y,z},s.velocity);
    }
}

void LakeTerrain::writeMesh(const std::string& path) {
  using nlohmann::json;
  json cover=json::array();
  for (int j=0;j<width-1;++j)
    for (int i=0;i<width-1;++i) cover.push_back(int(sample((i+.5)*cell-radius,(j+.5)*cell-radius).cover));
  std::ofstream out(path);
  out << json{{"width",width},{"cell",cell},{"radius",radius},{"z",heights()},{"cover",cover}};
  if (!out) throw std::runtime_error("Cannot write terrain mesh: "+path);
}
}
