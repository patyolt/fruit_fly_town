#include "fft/model/LakeTerrain.hpp"
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <fstream>
#include <mutex>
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
double waterfallDropMetres = 10;
double lakeScaleFactor = 1;
bool terrainStarted = false;
std::mutex terrainOptionsMutex;
void freezeTerrainOptions() {
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  terrainStarted = true;
}
// Village sites (setSites): none by default, which leaves every sample unchanged.
std::vector<LakeTerrain::Pad> requestedPads;
std::vector<LakeTerrain::Strip> requestedRoads;
constexpr double towerSites[][2]={{-60,-38},{-33,-36},{-8,-40},
                                  {-45,-62},{-20,-63},{59,-12},{70,16}};
LakeTerrain::Sample baseSample(double x, double y, double drop=waterfallDropMetres,
                               bool padded=true, double* clearance=nullptr);
const std::vector<LakeTerrain::Pad>& resolvedPads();
constexpr double lipSetback = 4, lipFaceWidth = .75;
double square(double x) { return x*x; }
double clamp(double x) { return std::clamp(x,0.,1.); }
double smooth(double x) { x=clamp(x); return x*x*(3-2*x); }
double bend(double t) { return 1.5*std::sin((t-42)*.075); }
double bendSlope(double t) { return .1125*std::cos((t-42)*.075); }
Vec3 downstream(const River& a, double t) {
  double slope=bendSlope(t);
  return Vec3(-a.ux+slope*a.uy,-a.uy-slope*a.ux,0).normalized();
}
double lakeEllipse(double x, double y, double scale=lakeScaleFactor) {
  double angle=std::atan2(y,x);
  return std::hypot(x/(40*scale),y/(28*scale))*
         (1+.018*std::sin(3*angle)+.012*std::cos(5*angle));
}
// Where a river meets the (scaled) shore. lakeEllipse is proportional to the
// distance from the centre, so a smaller lake keeps each mouth's clearance
// past the shore along the river's direction; the river reaches inward.
double riverMouth(const River& a) {
  if (lakeScaleFactor == 1) return a.mouth;
  return a.mouth-(1-lakeScaleFactor)/lakeEllipse(a.ux,a.uy,1);
}
double riverLevel(const River& a, double t, double drop=waterfallDropMetres) {
  const double lipLevel=poolLevel+drop;
  const double mouth=riverMouth(a);
  // Anchor the west valley, banks and buried source to the configured lip.
  // The 35 m near-level approach spans the full 33 m wet upper reach;
  // only the dry source continuation beyond it uses the upstream grade.
  if (a.ux == -1) {
    if (t >= lipT)
      return lipLevel+.001*std::min(t-lipT,35.)+.0045*std::max(0.,t-lipT-35.);
    if (mouth == a.mouth) return .03*std::clamp(t-a.mouth,0.,14.);
    // A smaller lake: the outlet's fall to the pool spreads over the longer reach.
    return poolLevel*std::clamp((t-mouth)/(a.mouth+14-mouth),0.,1.);
  }
  // Preserve the small rivers' gentle grades and lake junctions.
  if (mouth == a.mouth || t >= headT) return .033*std::max(0.,t-a.mouth);
  // A smaller lake: the same level at the head, regraded down to the new mouth.
  return .033*(headT-a.mouth)*std::max(0.,t-mouth)/(headT-mouth);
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
// Rounded ridged noise avoids the cusp of abs(noise) at sub-cell scales.
double ridged(double x, double y) {
  double n=noise(x,y);
  return 1-std::sqrt(n*n+.035);
}
double ridgeDetail(double x, double y) {
  double u=x+4*noise(x/30+3,y/30-7);
  double v=y+4*noise(x/30-9,y/30+2);
  // Buttresses/gullies (~30 m), broken ledges (~8 m), rounded joints (~2 m).
  return 6.0*(ridged(u/30,v/30)-.55)
       +1.6*noise(u/8+17,v/8-9)
       +.75*(ridged(u/8-3,v/8+11)-.55)
       +.16*noise(u/2-31,v/2+5);
}
double originalUplandHeight(double x, double y, bool continueSlope, bool sourceProfile) {
  double r=std::hypot(x,y), angle=std::atan2(y,x);
  // Keep angular relief at the edge, with no raised rim or radial noise crest.
  if (continueSlope && r > 107) { x*=107/r; y*=107/r; }
  constexpr double pi=3.14159265358979323846;
  constexpr double rim[] = {5,11,16,28,27,4,3.5,10,5};
  double sector=(angle < 0 ? angle+2*pi : angle)*4/pi;
  int k=std::min(7,int(sector));
  double rimHeight=rim[k]+(rim[k+1]-rim[k])*smooth(sector-k);
  double western=smooth((-x-15)/45)*smooth((y+38)/35);
  if (sourceProfile) {
    double rise=smooth((r-34)/76);
    double relief=rise+western*.15*std::sin(3.5*rise)*smooth((r-48)/25);
    double h=.55+(rimHeight-.55)*relief;
    double detail=noise(x*.055,y*.055)+.48*noise(x*.13+17,y*.13-9)
        +.22*noise(x*.29-31,y*.29+5)+.09*noise(x*.58,y*.58);
    h+=western*smooth((r-42)/30)*(2.4*detail
        -.8*square(1-std::abs(noise(x*.09+8,y*.09-6))));
    return h+.12*noise(x*.07,y*.07)*rise;
  }
  double interior=smooth((r-40)/28)*(1-smooth((r-89)/18));
  // Stagger the slope and its ledges rather than folding one continuous sheet.
  double offset=western*interior*(7*noise(x/30+8,y/30-4)
                               +2*noise(x/8-2,y/8+6));
  double rise=smooth((r-34+offset)/76);
  double h=.55+(rimHeight-.55)*rise;
  double ledges=.85*std::sin(h*1.6+1.8*noise(x/30,y/30));
  h+=western*interior*(ridgeDetail(x,y)+ledges);
  h+=.12*noise(x*.07,y*.07)*rise;
  return h;
}
// Move the west ridge as well as its carved valley. The full upper channel
// and buried head translate rigidly; only the distant dry shoulders blend out.
// The gorge carves through this raised backing with its original fixed profile.
double uplandHeight(double x, double y, bool continueSlope=true, bool sourceProfile=false,
                    double drop=waterfallDropMetres) {
  double h=originalUplandHeight(x,y,continueSlope,sourceProfile);
  if (drop == 10) return h;  // Preserve the default arithmetic exactly.
  double t=-x, lateral=-y-bend(t);
  double weight=smooth((t-lipT+8)/8)*(1-smooth((std::abs(lateral)-25)/20));
  return h+(drop-10)*weight;
}
// A broad clearing between the outlet and south shore. Rounded, slightly
// uneven edges enclose a 60 x 40 m core (x=-65..-5, y=-70..-30).
// The short shore bank and outer slopes absorb the grade; the rim is untouched.
double meadowOutline(double x, double y) {
  double outline=std::pow(square(square((x+35)/44))+
                          square(square((y+50)/28)),.25);
  outline+=.018*std::sin(x*.11+y*.08)*std::sin(y*.13);
  return outline;
}
double meadowWeight(double x, double y) {
  double clearing=1-smooth((meadowOutline(x,y)-1)/.22);
  double shore=(lakeEllipse(x,y)-1)*28*lakeScaleFactor;
  return clearing*smooth((shore-.5)/1.)*
         (1-smooth((std::hypot(x,y)-96)/4));
}
// Distance from (x, y) to a pad's rectangle (0 inside), in metres.
double padDistance(const LakeTerrain::Pad& pad, double x, double y) {
  double c=std::cos(pad.yaw), s=std::sin(pad.yaw), dx=x-pad.x, dy=y-pad.y;
  double u=dx*c+dy*s, v=dy*c-dx*s;
  return std::hypot(std::max(0.,std::abs(u)-pad.halfX),std::max(0.,std::abs(v)-pad.halfY));
}
// Flatten dry ground towards the pads' heights. Inside a rectangle the ground is exactly its
// z; between pads the target height is an inverse-square blend, so overlapping aprons stay
// smooth. A pad fades out near water (never a wet cell, nor its bank) and near the towers.
void applyPads(const std::vector<LakeTerrain::Pad>& pads, double x, double y,
               double waterClearance, LakeTerrain::Sample& s) {
  if (s.bed < s.surface) return;
  double weight=0, core=0, coreSum=0, sum=0, weighted=0;
  for (const auto& pad : pads) {
    double d=padDistance(pad,x,y);
    if (d >= pad.apron) continue;
    double w=1-smooth(d/pad.apron);
    w*=pad.bank ? smooth((waterClearance-.5)/1) : smooth((waterClearance-1)/2.5);
    for (const auto& tower : towerSites)
      w*=smooth((std::hypot(x-tower[0],y-tower[1])-12)/3);
    if (w <= 0) continue;
    weight=std::max(weight,w);
    if (d == 0) { core+=1; coreSum+=pad.z; continue; }
    sum+=1/(d*d); weighted+=pad.z/(d*d);
  }
  if (weight <= 0) return;
  double target=core > 0 ? coreSum/core : weighted/sum;
  s.bed=weight == 1 ? target : s.bed+(target-s.bed)*weight;
  s.surface=s.bed;
  s.velocity=Vec3::Zero();
  if (weight > .5) s.cover=LakeTerrain::Grass;
}
// Each heightfield vertex inside a pad's rectangle, as (x, y).
template <class F> void padVertices(const LakeTerrain::Pad& pad, F&& visit) {
  double reach=std::hypot(pad.halfX,pad.halfY);
  constexpr double cell=LakeTerrain::cell, radius=LakeTerrain::radius;
  for (double gy=std::ceil((pad.y-reach+radius)/cell);gy*cell-radius<=pad.y+reach;++gy)
    for (double gx=std::ceil((pad.x-reach+radius)/cell);gx*cell-radius<=pad.x+reach;++gx) {
      double x=gx*cell-radius, y=gy*cell-radius;
      if (padDistance(pad,x,y) == 0) visit(x,y);
    }
}
const std::vector<LakeTerrain::Pad>& resolvedPads() {
  static const auto pads=[] {
    auto result=requestedPads;
    size_t n=result.size();
    std::vector<double> area(n);
    for (size_t k=0;k<n;++k) {
      auto& pad=result[k];
      double sum=0, highest=-1e9;
      int count=0;
      padVertices(pad,[&](double x, double y) {
        auto s=baseSample(x,y,waterfallDropMetres,false);
        if (s.bed < s.surface) return;
        sum+=s.bed; highest=std::max(highest,s.bed); ++count;
      });
      pad.z=count == 0 ? baseSample(pad.x,pad.y,waterfallDropMetres,false).bed
                       : pad.bank ? highest : sum/count;
      area[k]=std::max(1,count);
    }
    // One height for pads of one group and for pads whose rectangles overlap (a lamp on a
    // square's hall pad): the highest if a bank pad is among them, else the area-weighted mean.
    std::vector<size_t> root(n);
    for (size_t k=0;k<n;++k) root[k]=k;
    auto find=[&](size_t k) { while (root[k] != k) k=root[k]=root[root[k]]; return k; };
    for (size_t a=0;a<n;++a)
      for (size_t b=a+1;b<n;++b) {
        bool joined=result[a].group >= 0 && result[a].group == result[b].group;
        if (!joined)
          padVertices(result[a],[&](double x, double y) { joined|=padDistance(result[b],x,y) == 0; });
        if (joined) root[find(a)]=find(b);
      }
    std::vector<double> sum(n,0), weight(n,0), highest(n,-1e9);
    std::vector<bool> bank(n,false);
    for (size_t k=0;k<n;++k) {
      size_t r=find(k);
      sum[r]+=result[k].z*area[k]; weight[r]+=area[k];
      highest[r]=std::max(highest[r],result[k].z);
      if (result[k].bank) bank[r]=true;
    }
    for (size_t k=0;k<n;++k) {
      size_t r=find(k);
      result[k].z=bank[r] ? highest[r] : sum[r]/weight[r];
    }
    for (auto& pad : result) {
      padVertices(pad,[&](double x, double y) {
        double clearance=0;
        auto s=baseSample(x,y,waterfallDropMetres,false,&clearance);
        applyPads(result,x,y,clearance,s);
        pad.error=std::max(pad.error,s.bed < s.surface ? 1e9 : std::abs(s.bed-pad.z));
      });
      pad.level=pad.error <= .002;
    }
    return result;
  }();
  return pads;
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
double catchmentHeight(double x, double y, double r, double drop) {
  double hills=uplandHeight(x,y,true,false,drop);
  // Continue the existing ridge into its outer apron before shaping the
  // dry source gullies and the broad valley closures below.
  double sourceApron=smooth((r-98)/6);
  if (sourceApron > 0)
    hills+=(uplandHeight(x,y,true,true,drop)-hills)*sourceApron;
  // Broad source gullies reach a low, intact saddle at the rim rather than
  // ending against the high angular upland as a vertical cap. Use the ray's
  // edge coordinates so these slopes continue rising all the way outward.
  if (r > 70) for (const River& a : rivers) {
    double ex=x*LakeTerrain::radius/r, ey=y*LakeTerrain::radius/r;
    double along=ex*a.ux+ey*a.uy;
    if (along < 90) continue;
    double lateral=-ex*a.uy+ey*a.ux-bend(headT);
    double slope=riverLevel(a,std::min(headT,r),drop)+2.8+.026*lateral*lateral;
    constexpr double join=2;
    double delta=hills-slope;
    double cap=std::max(0.,delta)+.25*join*square(clamp(1-std::abs(delta)/join));
    hills-=cap*smooth((r-70)/20)*smooth((along-90)/10);
  }
  return hills;
}
LakeTerrain::Sample baseSample(double x, double y, double drop, bool padded, double* clearance) {
  using Cover=LakeTerrain::Cover;
  constexpr Cover Grass=LakeTerrain::Grass, Mud=LakeTerrain::Mud,
                  Moss=LakeTerrain::Moss, Rock=LakeTerrain::Rock;
  double r=std::hypot(x,y);
  if (r > LakeTerrain::radius) {
    double scale=LakeTerrain::radius/r;
    x*=scale; y*=scale; r=LakeTerrain::radius;
  }
  double hills=catchmentHeight(x,y,r,drop);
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
  // The dry ground's rolls, crags and meadow benches keep their distance from the
  // original shore, so a smaller lake is ringed by flat ground at the shore level.
  double landClearance=waterClearance;
  if (lakeScaleFactor != 1) {
    double original=lakeEllipse(x,y,1);
    landClearance=original > 0 ? std::max(0.,r*(original-1)/original) : 0;
  }
  auto clearWater=[&](double distance) {
    waterClearance=std::min(waterClearance,distance);
    landClearance=std::min(landClearance,distance);
  };
  double bankClearance=100;
  for (const River& a : rivers) {
    double t=x*a.ux+y*a.uy;
    const double mouth=riverMouth(a);
    if (t < mouth-7) continue;
    double lateral=-x*a.uy+y*a.ux-bend(t);
    double level=riverLevel(a,t,drop), halfWidth=a.width, depth=a.depth;
    Vec3 velocity=downstream(a,t)*a.speed;
    // t grows upstream: recess the middle of the brink, tangent to the banks.
    // A sub-metre face follows the same horseshoe, opening into the old pool.
    double brinkT=lipT;
    if (a.ux == -1)
      brinkT+=lipSetback*square(std::max(0.,1-square(lateral/a.width)));
    double face=0, gorgeBed=0;
    if (a.ux == -1 && t < brinkT) {
      auto before=s;
      if (drop != 10) {
        // Keep the lower gorge and its dry joins on the original backing.
        // Blend its outer shoulders into the moving ridge rather than ending
        // the ridge uplift at a straight crease across the whole lip plane.
        double gorge=1-smooth((std::abs(lateral)-7)/7);
        double original=catchmentHeight(x,y,r,10);
        double backing=original+(hills-original)*(1-gorge);
        s={backing,backing,Vec3::Zero(),Grass};
        carve(lakeBed,0,Vec3::Zero());
      }
      // Extend the gorge under the recessed lip, leaving the pool and outlet intact.
      double gorgeT=std::min(t,lipT);
      if (t >= lipT) level=poolLevel;
      double q=square((gorgeT-65)/9)+square(lateral/7);
      auto gorgeCarve=[&](double bed) {
        // A rounded join at the top of a cliff avoids a one-cell crease.
        // The pool, outlet and their low banks retain their exact profiles.
        double joinWidth=3*smooth((std::min(s.bed,bed)-poolLevel-1.3)/3);
        if (joinWidth > 0) {
          double join=clamp(1-std::abs(s.bed-bed)/joinWidth);
          bed=std::min(s.bed,bed)-.25*joinWidth*join*join;
        }
        carve(bed,poolLevel,velocity);
      };
      double wall=poolLevel-2.5+2.5*square(q);
      // Sculpt only the dry gorge above the unchanged pool and moss bank.
      double dry=smooth((wall-poolLevel-1.3)/3);
      wall+=dry*(.8*ridgeDetail(x,y)+.35*noise(x/3+5,y/3));
      gorgeCarve(wall);
      double poolRadius=std::sqrt(q);
      double poolDistance=poolRadius > 0 ? std::max(0.,(poolRadius-1)*
          std::hypot(t-65,lateral)/poolRadius) : 0;
      clearWater(poolDistance);
      halfWidth=4;
      depth=1.25;
      double beyond=std::max(0.,std::abs(lateral)-halfWidth);
      double outer=smooth((beyond-8)/6);
      // A lengthened outlet crosses the old lake floor as a plain channel: no talus
      // below the original mouth, whose relief would dig pits into the flat ground.
      if (mouth != a.mouth) outer*=smooth((t-a.mouth)/8);
      double end=2*square(std::max(0.,t-58));
      // The outlet's dry outer sides become broken talus rather than a long
      // quadratic wall. Its bed, banks and connection to the pool are fixed.
      end/=1+outer*.6*std::max(0.,t-58);
      double outlet=level+channelBed(std::abs(lateral),halfWidth,depth)+end;
      outlet+=outer*(1.1*ridgeDetail(x,y)+.35*noise(x/3,y/3));
      if (outlet > poolLevel+1.3) gorgeCarve(outlet);
      else carve(outlet,level,velocity);
      clearWater(std::hypot(beyond,std::max(0.,t-58)));
      bankClearance=std::min(bankClearance,beyond);
      double faceWidth=lipFaceWidth*(1-smooth((std::abs(lateral)-a.width)/.5));
      if (t > brinkT-2*LakeTerrain::cell && std::abs(lateral) < a.width+.5)
        s.cover=Rock;
      if (faceWidth == 0 || t <= brinkT-faceWidth) continue;
      face=smooth((brinkT-t)/faceWidth);
      gorgeBed=s.bed;
      s=before;
      level=riverLevel(a,std::max(t,lipT),drop);
      halfWidth=a.width;
      depth=a.depth;
    }
    // A slightly wider calm reach, narrowing back to the original 12 m lip.
    if (a.ux == -1) halfWidth+=.9*smooth((t-lipT)/5)*
                                              (1-smooth((t-lipT-20)/10));
    double d=std::abs(lateral), beyond=std::max(0.,d-halfWidth);
    // Flat inlet cross-section, rounded 35 cm bank and eight-metre
    // floodplain (<90 cm above water), then a 20-degree valley side.
    double bed=level+channelBed(d,halfWidth,depth);
    if (a.ux == -1) {
      // Beyond the eight-metre floodplain: stagger the outer valley sides into
      // buttresses and scree aprons, leaving all river banks and beds intact.
      double outer=smooth((beyond-8)/6)*(1-smooth((r-98)/7));
      double relief=1.25*ridgeDetail(x,y)+.55*std::sin(t*.48+
                                                   2*noise(x/30,y/30));
      double depthLimit=std::max(.05,.65*(bed-level-.85));
      bed+=outer*relief/(1+std::abs(relief)/depthLimit);
    }
    if (a.ux == -1) {
      // The sheer break belongs to the waterfall and its immediate gorge,
      // rather than continuing as a straight crease across the whole ridge.
      double shoulder=(1-smooth((t-lipT)/8))*smooth((beyond-8)/8);
      if (shoulder > 0) bed=hills+(bed-hills)*(1-shoulder);
    }
    bool lip=a.ux == -1 && t < brinkT+2;
    // Outside the floodplain, release the valley into the upland over a
    // broad slope. Stagger its shoulders so the edge cannot become a thin
    // concentric sheet. The wet cross-section and its eight-metre banks stay.
    double apron=smooth((beyond-8)/16);
    double shoulderStart=70+4*noise(x/23+5,y/23-8);
    double closure=smooth((r-107+(107-shoulderStart)*apron)/
                         (2.5+(107-shoulderStart)*apron));
    if (closure > 0) {
      // End the buried head inside the disc. Converging to hills exactly
      // leaves neither a notch nor a ledge where the source meets the edge.
      double sourceHills=std::max(uplandHeight(x,y,true,true,drop),
          uplandHeight(x,y,false,true,drop)+
          smooth((r-100)/9)*(.6+.6*noise(x*.23,y*.23)));
      double target=std::max(sourceHills,level+2.5);
      double dryJoin=std::max(apron,smooth((r-108.3)/1.2));
      target+=(std::max(hills,level+2.5)-target)*dryJoin;
      double closed=bed*(1-closure)+target*closure;
      // Above the wet head, keep climbing to the edge instead of flattening
      // into the crown of a short, near-vertical smoothstep wall.
      double dry=smooth((closed-level-.04)/.4)*(1-apron);
      double ramp=clamp((r-107.6)/2.4);
      double source=std::max(level+.04,
          bed*(1-ramp)+std::max(hills,level+2.5)*ramp);
      bed=closed+(source-closed)*dry;
    }
    // Centimetre-scale irregularities break up the otherwise uniform shelf.
    bed+=.045*noise(x*.31+7,y*.31-13)*smooth(beyond/.9)*
                                                (1-smooth((beyond-6)/3))*(1-closure);
    // Round the dry junction of valley side and ridge without moving banks.
    double joinWidth=3*smooth((beyond-8)/4)*(1-smooth((r-106)/3.5))*
        smooth((std::min(s.bed,bed)-level-1.3)/3);
    if (joinWidth > 0) {
      double join=clamp(1-std::abs(s.bed-bed)/joinWidth);
      bed=std::min(s.bed,bed)-.25*joinWidth*join*join;
    }
    if (face > 0) bed+=(gorgeBed-bed)*face;
    carve(bed,face > 0 ? poolLevel : level,velocity,lip);
    clearWater(std::hypot(beyond,std::max(0.,t-headT)));
    bankClearance=std::min(bankClearance,beyond);
  }

  if (s.bed >= s.surface) {
    double clearing=meadowWeight(x,y);
    // Three uneven benches spread the meadow's western escarpment across
    // its dry apron. Warped risers make gullies and projecting grassy spurs;
    // all terms vanish on the original flat clearing and at the outer join.
    double distance=28*std::max(0.,meadowOutline(x,y)-1);
    double escarpment=smooth((-x-42)/22)*smooth((-y-12)/16)*
                      smooth((landClearance-6)/6)*(1-smooth((r-94)/13));
    double warp=smooth(distance/5)*(1-smooth((distance-27)/9))*
        (2.5*noise(x/15+7,y/15-4)+1.3*noise(x/6-5,y/6+9));
    double d=distance+warp;
    double terraces=.30*smooth(d/9)+.34*smooth((d-12)/8)+
                    .36*smooth((d-24)/12);
    double ordinary=1-clearing;
    double profile=ordinary+(terraces-ordinary)*escarpment;
    s.bed=1+(s.bed-1)*profile;
    // Gentle rolling ground and faint hummocks stop six metres from water.
    // Leave the ridge detail and the flat meadow untouched.
    double ridge=smooth((-x-15)/45)*smooth((y+38)/35);
    double rolls=.65*noise(x/23+12,y/23-6)+.35*noise(x/15-7,y/15+9)
                +.10*noise(x/3.5+23,y/3.5-17)+.04*noise(x/2-9,y/2+14);
    s.bed+=rolls*smooth((landClearance-6)/6)*(1-clearing)*(1-ridge)*
           (1-smooth((r-92)/15));
    double crags=.85*noise(x/9+3,y/9-11)+.28*noise(x/4-7,y/4+19);
    s.bed+=crags*smooth((r-72)/14)*(1-smooth((r-99)/8))*
           smooth((landClearance-8)/8)*(1-ridge)*(1-clearing);
    if (clearing == 1) s.cover=Grass;
    s.surface=s.bed;
    s.velocity=Vec3::Zero();
    if (distance > 1 && distance < 11 && escarpment > .3 &&
        noise(x/2.5+9,y/2.5-14) > .35) s.cover=Rock;
    if (s.cover != Rock && clearing < 1) {
      double bankWidth=2.7+.6*noise(x*.19+4,y*.19-12);
      bool damp=waterClearance < 3.8 && s.bed < 1.3 &&
                noise(x*.27-3,y*.27+11) > .55;
      s.cover=waterClearance < bankWidth || damp ? Moss : Grass;
    }
  }
  // Two dry east-bank clearings, between the northeast and southeast rivers.
  // A rotated 10 m footprint plus 3 m margin fits inside each 17.6 m core;
  // the five-metre smooth apron is wholly outside the river banks and lake.
  if (s.bed == s.surface && waterClearance > 5 && bankClearance > 8) {
    constexpr double pads[][3]={{59,-12,2.5},{70,16,3.5}};
    for (const auto& pad : pads) {
      double distance=std::hypot(std::max(0.,std::abs(x-pad[0])-8.8),
                                 std::max(0.,std::abs(y-pad[1])-8.8));
      double weight=1-smooth(distance/5);
      if (weight <= 0) continue;
      s.bed+=(pad[2]-s.bed)*weight;
      s.surface=s.bed;
      s.cover=Grass;
    }
  }
  if (clearance) *clearance=waterClearance;
  if (padded && !requestedPads.empty()) applyPads(resolvedPads(),x,y,waterClearance,s);
  return s;
}
// Sculpt the same bed consumed by the collision grid, water seeding and export.
LakeTerrain::Sample terrainSample(double x, double y) {
  auto s=baseSample(x,y);
  for (const auto& rock : LakeTerrain::rocks()) {
    double dx=x-rock.x, dy=y-rock.y;
    if (std::abs(dx)>rock.a || std::abs(dy)>rock.a) continue;
    double co=std::cos(rock.yaw), si=std::sin(rock.yaw);
    double u=(dx*co+dy*si)/rock.a, v=(dy*co-dx*si)/rock.b;
    double q=u*u+v*v;
    if (q >= 1) continue;
    double cap=rock.z0+rock.c*std::sqrt(1-q);
    double rise=std::max(0.,cap-s.bed);
    // Round the buried seam and outer shoulder over a fraction of the footprint.
    // The crown retains the ellipsoid height; no cell can be lowered into a pit.
    rise*=smooth(rise/.12)*smooth((1-std::sqrt(q))/.35);
    s.bed+=rise;
    s.surface=std::max(s.surface,s.bed);
    if (s.bed == s.surface) s.velocity=Vec3::Zero();
    s.cover=LakeTerrain::Rock;
  }
  return s;
}
}
void LakeTerrain::setLakeScale(double scale) {
  if (!std::isfinite(scale) || scale < .4 || scale > 1)
    throw std::invalid_argument("Lake scale must be finite and within 0.4..1");
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  if (scale == lakeScaleFactor) return;
  if (terrainStarted)
    throw std::logic_error("Lake scale must be set before terrain sampling or inlets; restart to change it");
  lakeScaleFactor = scale;
}

double LakeTerrain::lakeScale() {
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  return lakeScaleFactor;
}

void LakeTerrain::setWaterfallDrop(double metres) {
  if (!std::isfinite(metres) || metres < 6 || metres > 20)
    throw std::invalid_argument("Waterfall drop must be finite and within 6..20 metres");
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  if (metres == waterfallDropMetres) return;
  if (terrainStarted)
    throw std::logic_error("Waterfall drop must be set before terrain sampling or inlets; restart to change it");
  waterfallDropMetres = metres;
}

void LakeTerrain::setSites(const std::vector<Pad>& pads, const std::vector<Strip>& roads) {
  for (const auto& pad : pads)
    if (!std::isfinite(pad.x) || !std::isfinite(pad.y) || !std::isfinite(pad.yaw) || !(pad.halfX > 0) ||
        !(pad.halfY > 0) || !(pad.apron > 0) || pad.halfX > 50 || pad.halfY > 50 || pad.apron > 20)
      throw std::invalid_argument("A level pad needs a finite centre and positive half sizes and apron");
  for (const auto& road : roads)
    if (!std::isfinite(road.ax+road.ay+road.bx+road.by) || !(road.halfWidth > 0))
      throw std::invalid_argument("A road needs finite points and a positive width");
  auto same=[&] {
    if (pads.size() != requestedPads.size() || roads.size() != requestedRoads.size()) return false;
    for (size_t k=0;k<pads.size();++k) {
      const Pad &a=pads[k], &b=requestedPads[k];
      if (a.x != b.x || a.y != b.y || a.yaw != b.yaw || a.halfX != b.halfX || a.halfY != b.halfY ||
          a.apron != b.apron || a.bank != b.bank || a.group != b.group) return false;
    }
    for (size_t k=0;k<roads.size();++k) {
      const Strip &a=roads[k], &b=requestedRoads[k];
      if (a.ax != b.ax || a.ay != b.ay || a.bx != b.bx || a.by != b.by || a.halfWidth != b.halfWidth) return false;
    }
    return true;
  };
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  if (same()) return;
  if (terrainStarted)
    throw std::logic_error("Village pads and roads must be set before terrain sampling or inlets; restart to change them");
  requestedPads=pads;
  requestedRoads=roads;
}

const std::vector<LakeTerrain::Pad>& LakeTerrain::pads() {
  freezeTerrainOptions();
  return resolvedPads();
}

double LakeTerrain::waterfallDrop() {
  std::lock_guard<std::mutex> lock(terrainOptionsMutex);
  return waterfallDropMetres;
}

const std::vector<LakeTerrain::Boulder>& LakeTerrain::rocks() {
  freezeTerrainOptions();
  static const auto stones=[] {
    std::vector<Boulder> result;
    // Explicit integer generator and conversion: independent of std::rand and
    // implementation-defined standard-library distribution algorithms.
    uint32_t state=0x4b1d39a7u;
    auto random=[&]() { state=1664525u*state+1013904223u; return double(state)/4294967296.; };
    constexpr double pi=3.14159265358979323846;
    // The tower sites of TowerTown (test_towers checks every rock against them).
    const auto& towers=towerSites;
    for (int kind=0;kind<2;++kind) {
      int count=0;
      for (int attempt=0;count<(kind == 0 ? 40 : 60) && attempt<100000;++attempt) {
        Boulder rock{};
        rock.kind=kind;
        rock.a=kind == 0 ? .5+.8*random() : .8+1.7*random();
        rock.b=rock.a*(.6+.4*random());
        rock.c=kind == 0 ? .35+.45*random() : .5+1.1*random();
        rock.yaw=2*pi*random();
        if (kind == 0) {
          int reach=int(5*random());
          if (reach == 4) {
            double angle=2*pi*random();
            rock.x=40*lakeScaleFactor*std::cos(angle); rock.y=28*lakeScaleFactor*std::sin(angle);
            double scale=1.004/lakeEllipse(rock.x,rock.y);
            rock.x*=scale; rock.y*=scale;
            rock.yaw=std::atan2(28*std::cos(angle),-40*std::sin(angle));
          } else {
            const auto& river=rivers[reach];
            double start=reach == 0 ? 84 : riverMouth(river)+9;
            double t=start+(99-start)*random();
            // Consecutive proposals sometimes share a short bank reach, making
            // loose pairs/triples without a regularly spaced row of stones.
            if (count%3 && !result.empty() && random()<.55) {
              const auto& last=result.back();
              double along=last.x*river.ux+last.y*river.uy;
              if (along>start && along<96) t=along+2+2*random();
            }
            double width=river.width+(reach == 0 ? .9*(1-smooth((t-lipT-20)/10)) : 0);
            double lateral=bend(t)+(random()<.5 ? -1 : 1)*(width+.45+.25*random());
            rock.x=t*river.ux-lateral*river.uy;
            rock.y=t*river.uy+lateral*river.ux;
            rock.yaw=std::atan2(river.uy,river.ux)+.25*(random()-.5);
          }
        } else {
          rock.x=208*(random()-.5); rock.y=208*(random()-.5);
        }
        double x=rock.x, y=rock.y, margin=rock.a+.5;
        if (std::hypot(x,y)>=radius-6-margin || meadowWeight(x,y)>0) continue;
        bool excluded=false;
        for (const auto& tower : towers)
          if (std::hypot(x-tower[0],y-tower[1])<30+margin) excluded=true;
        Vec3 route(33.6,-15.9,0), offset(x+46,y-38.6,0);
        // Distance to the infinite fruit-route line, including a footprint margin.
        if (std::abs(offset.x()*route.y()-offset.y()*route.x())/route.norm()<6+margin)
          excluded=true;
        if (std::hypot(x,y)<9+margin) excluded=true;
        for (const auto& river : rivers) {
          double t=x*river.ux+y*river.uy;
          double d=std::abs(-x*river.uy+y*river.ux-bend(t));
          if (t<riverMouth(river)-7) continue;
          if (river.ux == -1 && t<84+margin && d<13+margin) excluded=true;
          if (t>100-margin && d<river.width+6+margin) excluded=true;
          double width=river.width+(river.ux == -1 ? .9*smooth((t-lipT)/5)*
                                                    (1-smooth((t-lipT-20)/10)) : 0);
          if (d<width+(kind == 0 ? .4 : 9+margin)) excluded=true;
          if (kind == 0) {
            double angle=rock.yaw-std::atan2(river.uy,river.ux);
            double across=std::hypot(rock.a*std::sin(angle),rock.b*std::cos(angle));
            // Only the outermost 40 cm of wet bank may meet a footprint;
            // the full flowing cross-section stays open on the 50 cm grid.
            if (d-across<width-.4) excluded=true;
          }
        }
        // Reject the whole footprint at meadow edges as well as its centre.
        for (int k=0;k<16;++k) {
          double angle=2*pi*k/16;
          if (meadowWeight(x+margin*std::cos(angle),y+margin*std::sin(angle))>0)
            excluded=true;
        }
        // Clear of the village's level pads and roads (by two metres beyond the footprint).
        for (const auto& pad : requestedPads)
          if (padDistance(pad,x,y)<2+rock.a) excluded=true;
        for (const auto& road : requestedRoads) {
          double dx=road.bx-road.ax, dy=road.by-road.ay, length=dx*dx+dy*dy;
          double t=length > 0 ? std::clamp(((x-road.ax)*dx+(y-road.ay)*dy)/length,0.,1.) : 0;
          if (std::hypot(x-road.ax-t*dx,y-road.ay-t*dy)<road.halfWidth+2+rock.a) excluded=true;
        }
        // Use the original terrain for deterministic placement/rejection so a
        // west-ridge change cannot reshuffle rocks on the other rivers.
        auto ground=baseSample(x,y,10);
        if (ground.bed<ground.surface) excluded=true;
        if (kind == 1) {
          // The original footprint: a smaller lake leaves its ring of flat ground clear.
          if (lakeEllipse(x,y,1)<1+(7+margin)/28) excluded=true;
          double slope=std::hypot(baseSample(x+.5,y,10).bed-baseSample(x-.5,y,10).bed,
                                  baseSample(x,y+.5,10).bed-baseSample(x,y-.5,10).bed);
          double density=.12+.65*smooth((slope-.12)/.5)+.2*smooth((ground.bed-8)/10);
          if (random()>density) excluded=true;
        }
        for (const auto& other : result)
          if (std::hypot(x-other.x,y-other.y)<rock.a+other.a+.3) excluded=true;
        if (excluded) continue;
        rock.z0=(waterfallDropMetres == 10 ? ground.bed : baseSample(x,y).bed)-.3*rock.c;
        result.push_back(rock);
        ++count;
      }
    }
    if (result.size()!=100) throw std::runtime_error("Cannot place showcase boulders");
    return result;
  }();
  return stones;
}

LakeTerrain::Sample LakeTerrain::sample(double x, double y) {
  freezeTerrainOptions();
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
    double r=std::hypot(x,y);
    double ridge=smooth((-x-15)/45)*smooth((y+38)/35);
    double broken=smooth((r-80)/15)*(1-ridge*(1-smooth((r-98)/8)));
    double meadowSlope=smooth((-x-42)/22)*smooth((-y-12)/16);
    double threshold=.48+.13*boundary+
                     std::max(broken,meadowSlope)*(.28+.10*boundary);
    if (slope > threshold) s.cover=Rock;
  }
  return s;
}

const std::vector<float>& LakeTerrain::heights() {
  freezeTerrainOptions();
  static const auto grid = [] {
    std::vector<float> result;
    for (int j=0;j<width;++j)
      for (int i=0;i<width;++i) result.push_back(float(terrainSample(i*cell-radius,j*cell-radius).bed));
    return result;
  }();
  return grid;
}

std::vector<Fountain> LakeTerrain::inlets() {
  freezeTerrainOptions();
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
  freezeTerrainOptions();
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

double LakeTerrain::surfaceAt(double x, double y, Vec3& normal) {
  double gx=std::clamp((x+radius)/cell,0.,width-1-1e-9), gy=std::clamp((y+radius)/cell,0.,width-1-1e-9);
  int i=int(gx), j=int(gy);
  const float* row=heights().data()+j*width+i;
  double u=gx-i, v=gy-j;
  double dx=u>=v ? row[1]-row[0] : row[width+1]-row[width];
  double dy=u>=v ? row[width+1]-row[1] : row[width]-row[0];
  normal=Vec3(-dx/cell,-dy/cell,1).normalized();
  return row[0]+u*dx+v*dy;
}

void LakeTerrain::writeMesh(const std::string& path) {
  using nlohmann::json;
  json cover=json::array();
  for (int j=0;j<width-1;++j)
    for (int i=0;i<width-1;++i) cover.push_back(int(sample((i+.5)*cell-radius,(j+.5)*cell-radius).cover));
  json stones=json::array();
  for (const auto& rock : rocks())
    stones.push_back({rock.x,rock.y,rock.z0,rock.a,rock.b,rock.c,rock.yaw,rock.kind});
  std::ofstream out(path);
  out << json{{"width",width},{"cell",cell},{"radius",radius},{"z",heights()},{"cover",cover},{"rocks",stones},
                {"lake_scale",lakeScale()}};
  if (!out) throw std::runtime_error("Cannot write terrain mesh: "+path);
}
}
