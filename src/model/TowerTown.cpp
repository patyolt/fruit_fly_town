#include "fft/model/TowerTown.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <stdexcept>

namespace fft {
TowerTown::TowerTown() {
  constexpr double pi=3.14159265358979323846;
  towers={{{-60,-38,0,8*pi/180,4,19}, {-33,-36,0,-6*pi/180,6,27},
           {-8,-40,0,13*pi/180,5,23}, {-45,-62,0,-12*pi/180,5,23},
           {-20,-63,0,4*pi/180,4,19}, {59,-12,0,-9*pi/180,6,27},
           {70,16,0,15*pi/180,5,23}}};
  for (size_t tower=0;tower<towers.size();++tower) {
    auto& t=towers[tower];
    brickRanges_[tower][0]=bricks.size();
    timberRanges_[tower][0]=timber.size();
    t.z=LakeTerrain::sample(t.x,t.y).bed;
    Parts parts=build(t);
    bricks.insert(bricks.end(),parts.bricks.begin(),parts.bricks.end());
    timber.insert(timber.end(),parts.timber.begin(),parts.timber.end());
    brickRanges_[tower][1]=bricks.size();
    timberRanges_[tower][1]=timber.size();
  }
}

TowerTown::Parts TowerTown::build(const Tower& t) {
  constexpr double pi=3.14159265358979323846;
  constexpr double slop=1e-4, pitch=.16-slop;
  Parts out;
  std::vector<Box>& bricks=out.bricks;
  std::vector<Box>& timber=out.timber;
  {
    auto box=[&](std::vector<Box>& parts, Vec3 p, Vec3 size, Vec3 rotation=Vec3::Zero()) {
      double c=std::cos(t.yaw), s=std::sin(t.yaw);
      p=Vec3(t.x+c*p.x()-s*p.y(),t.y+s*p.x()+c*p.y(),t.z+p.z());
      rotation.z()+=t.yaw;
      parts.push_back({p,size,rotation});
    };
    auto wood=[&](Vec3 p, Vec3 size) { box(timber,p,size); };
    // Perimeter members meet at corners without intruding into the brickwork.
    auto ring=[&](double half, double depth, double z, double height) {
      for (int sign : {-1,1}) {
        wood({0,sign*(half-depth/2),z},{2*half,depth,height});
        wood({sign*(half-depth/2),0,z},{depth,2*(half-depth),height});
      }
    };
    for (int section=0;section<t.sections;++section) {
      double base=4.*section;
      for (int plank=0;plank<24;++plank)
        wood({-4.77+(plank+.5)*9.54/24,0,base+.08-slop},{9.54/24-.01,9.54,.16});
      // Twenty-three touching courses, then a band closing the exact 4 m module.
      double bandBottom=base-slop+22*pitch+.16-slop;
      ring(5.04,.30,(bandBottom+base+4)/2,base+4-bandBottom);
      for (int face=0;face<4;++face) {
        bool alongX=face<2;
        int sign=face%2 ? 1 : -1;
        auto faceWood=[&](int course, double length) {
          double z=-slop+course*pitch+.08;
          Vec3 p=alongX ? Vec3(0,sign*4.89,base+z) : Vec3(sign*4.89,0,base+z);
          wood(p,alongX ? Vec3(length,.22,.16) : Vec3(.22,length,.16));
        };
        faceWood(7,3.3); // Sill replaces a course, supported across its underside.
        faceWood(18,4.0); // 0.34 m of jamb bearing beyond each opening edge.
      }
      for (int course=0;course<23;++course) {
        double bottom=-slop+course*pitch;
        for (int face=0;face<4;++face) {
          bool alongX=face<2, through=alongX == (course%2 == 0);
          int sign=face%2 ? 1 : -1;
          double lo=through ? -5 : -4.77, hi=-lo;
          auto lay=[&](double begin, double end) {
            // Full bricks on a .46 m grid. Alternating through corners
            // shifts the wall start by .23 m, giving the half-module bond.
            // Cut ends to fit. Split short remainders across the last
            // two bricks so no closure dimension falls below .15 m.
            double p=begin;
            while (p<end-.149999) {
              double length=std::min(.45,end-p);
              double remainder=end-(p+length+.01);
              if (remainder>0 && remainder<.15) length=(end-p-.01)/2;
              if (length<.15) break;
              Vec3 centre=alongX ? Vec3(p+length/2,sign*4.89,base+bottom+.08)
                                    : Vec3(sign*4.89,p+length/2,base+bottom+.08);
              box(bricks,centre,{length,.22,.16},{0,0,alongX ? 0 : pi/2});
              p+=length+.01;
            }
          };
          if (course>=7 && course<=18) {
            double edge=course==18 ? 2.01 : 1.66;
            lay(lo,-edge); lay(edge,hi);
          } else lay(lo,hi);
        }
      }
    }
    double top=4.*t.sections;
    // Full-span planks bear at both ends on the band. Their centres remain
    // inside its footprint even at the two outermost strips.
    for (int i=0;i<28;++i)
      wood({0,-5.04+(i+.5)*10.08/28,top+.10-slop},{10.8,10.08/28-.01,.20});
    // Three vertical post stages step inward on load-bearing rail rings.
    // Horizontal end faces give loose boxes finite bearing, unlike the former
    // steep diagonal posts and rails intersecting their middles.
    double supportTop=top+.20-slop;
    for (int stage=0;stage<3;++stage) {
      double half=3.24-.04*stage;
      double railTop=top+.20+(stage+1)*2.6/3+slop;
      double railBottom=railTop-.16;
      double postBottom=supportTop-slop, postTop=railBottom+slop;
      for (int ix=-1;ix<=1;++ix) for (int iy=-1;iy<=1;++iy) {
        if (ix==0 && iy==0) continue;
        wood({ix*(half-.12),iy*(half-.12),(postBottom+postTop)/2},
             {.24,.24,postTop-postBottom});
      }
      ring(half,.24,(railBottom+railTop)/2,.16);
      supportTop=railTop;
    }
    for (int i=0;i<18;++i)
      wood({-3.3+(i+.5)*6.6/18,0,supportTop-slop+.10},{6.6/18-.01,6.6,.20});
  }
  return out;
}

TowerTown::Parts TowerTown::partsForTower(size_t index) const {
  if (index>=towers.size()) throw std::out_of_range("Tower index");
  const auto& b=brickRanges_[index];
  const auto& t=timberRanges_[index];
  return {{bricks.begin()+b[0],bricks.begin()+b[1]},
          {timber.begin()+t[0],timber.begin()+t[1]}};
}

void TowerTown::write(const std::string& path) const {
  std::ofstream out(path);
  out.imbue(std::locale::classic());
  out << std::fixed << std::setprecision(4) << "{\"towers\":[";
  bool first=true;
  for (const auto& t : towers) {
    if (!first) out << ',';
    first=false;
    out << "{\"x\":" << t.x << ",\"y\":" << t.y << ",\"z\":" << t.z
        << ",\"yaw\":" << t.yaw << ",\"sections\":" << t.sections << ",\"height\":" << t.height << '}';
  }
  auto parts=[&](const char* name, const std::vector<Box>& boxes, bool euler) {
    out << "],\"" << name << "\":[";
    bool firstPart=true;
    for (const auto& b : boxes) {
      if (!firstPart) out << ',';
      firstPart=false;
      for (int i=0;i<3;++i) out << b.centre[i] << ',';
      for (int i=0;i<3;++i) out << b.size[i] << ',';
      if (euler) out << b.rotation.x() << ',' << b.rotation.y() << ',';
      out << b.rotation.z();
    }
  };
  parts("bricks",bricks,false);
  parts("timber",timber,true);
  out << "]}\n";
  if (!out) throw std::runtime_error("Cannot write tower geometry: "+path);
}
}
