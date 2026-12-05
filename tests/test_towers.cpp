#include "check.hpp"
#include "fft/model/TowerTown.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/LakeTerrain.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include <Eigen/Geometry>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <tuple>
#include <unordered_set>

using namespace fft;
using Box=TowerTown::Box;
using Mat=Eigen::Matrix3d;
Mat rotation(const Box& b) {
  return (Eigen::AngleAxisd(b.rotation.z(),Vec3::UnitZ())*
          Eigen::AngleAxisd(b.rotation.y(),Vec3::UnitY())*
          Eigen::AngleAxisd(b.rotation.x(),Vec3::UnitX())).toRotationMatrix();
}
bool overlap(const Box& a, const Box& b) {
  Mat ra=rotation(a), rb=rotation(b);
  Vec3 delta=b.centre-a.centre;
  auto separated=[&](Vec3 axis) {
    if (axis.squaredNorm()<1e-12) return false;
    axis.normalize();
    double extent=(ra.transpose()*axis).cwiseAbs().dot(a.size/2)+
                  (rb.transpose()*axis).cwiseAbs().dot(b.size/2);
    return std::abs(delta.dot(axis))>=extent-1e-7;
  };
  for (int i=0;i<3;++i) {
    if (separated(ra.col(i)) || separated(rb.col(i))) return false;
    for (int j=0;j<3;++j) if (separated(ra.col(i).cross(rb.col(j)))) return false;
  }
  return true;
}

int main(int argc, char** argv) {
  TowerTown town;
  require(town.towers.size()==7,"Seven towers required");
  require(town.bricks.size()>40000 && town.bricks.size()<100000,"Unexpected brick count");
  for (const auto& b : town.bricks) {
    require(b.centre.allFinite() && b.rotation.allFinite(),"Invalid brick transform");
    require(b.size.x()>=.15-1e-9 && b.size.x()<=.45+1e-9 &&
            near(b.size.y(),.22) && near(b.size.z(),.16),"Invalid brick dimensions");
  }
  // Interlocking corners already shift the wall start by half a module.
  // Check the actual joints so a second offset cannot accidentally cancel it.
  std::vector<double> joints[2][4];
  const auto& first=town.towers.front();
  Mat inverse=Eigen::AngleAxisd(-first.yaw,Vec3::UnitZ()).toRotationMatrix();
  for (const auto& b : town.bricks) {
    Vec3 local=inverse*(b.centre-Vec3(first.x,first.y,first.z));
    for (int course=0;course<2;++course) {
      if (!near(local.z(),.08-1e-4+course*(.16-1e-4))) continue;
      for (int face=0;face<4;++face) {
        bool alongX=face<2;
        double lateral=alongX ? local.y() : local.x();
        if (!near(lateral,face%2 ? 4.89 : -4.89)) continue;
        double joint=(alongX ? local.x() : local.y())+b.size.x()/2;
        if (std::abs(joint)<3) joints[course][face].push_back(joint);
      }
    }
  }
  for (int face=0;face<4;++face) {
    require(joints[0][face].size()>10 && joints[1][face].size()>10,"Missing wall courses");
    for (double a : joints[0][face]) for (double b : joints[1][face])
      require(std::abs(a-b)>.20,"Running-bond joints align across courses");
  }
  for (size_t n=0;n<town.towers.size();++n) {
    const auto& t=town.towers[n];
    require(t.height==19 || t.height==23 || t.height==27,"Invalid tower height");
    require(t.height==t.sections*4+3,"Incorrect section count");
    double c=std::cos(t.yaw), s=std::sin(t.yaw), low=1e9, high=-1e9;
    // Sample the footprint and its four-metre Euclidean buffer every 25 cm.
    // Sampling through 4.5 m gives headroom for the water sampling lattice.
    for (int j=-38;j<=38;++j) for (int i=-38;i<=38;++i) {
      double x=i*.25,y=j*.25;
      double distance=std::hypot(std::max(0.,std::abs(x)-5),std::max(0.,std::abs(y)-5));
      if (distance>4.5) continue;
      auto terrain=LakeTerrain::sample(t.x+c*x-s*y,t.y+s*x+c*y);
      require(terrain.surface==terrain.bed,"Tower too close to water");
      if (std::abs(x)<=5 && std::abs(y)<=5) {
        low=std::min(low,terrain.bed); high=std::max(high,terrain.bed);
        require(terrain.cover==LakeTerrain::Grass,"Footprint must be grass");
      }
    }
    require(high-low<.05 && near(t.z,low,.05),"Footprint is not level");
    if (n<5) require(near(low,1) && near(high,1),"Meadow plateau changed");
    Box footprint{{t.x,t.y,t.z+.5},{10,10,1},{0,0,t.yaw}};
    for (size_t k=0;k<n;++k) {
      const auto& other=town.towers[k];
      require(!overlap(footprint,{{other.x,other.y,t.z+.5},{10,10,1},{0,0,other.yaw}}),
              "Tower footprints overlap");
    }
  }
  // Boulders are terrain geometry, with the same public list used by Blender.
  int rockCounts[2]={0,0};
  const auto& stones=LakeTerrain::rocks();
  for (const auto& rock : stones) {
    require(rock.kind==0 || rock.kind==1,"Unknown rock kind");
    ++rockCounts[rock.kind];
    require(rock.a>= (rock.kind==0 ? .5 : .8) && rock.a<= (rock.kind==0 ? 1.3 : 2.5) &&
            rock.b>=.6*rock.a && rock.b<=rock.a &&
            rock.c>= (rock.kind==0 ? .35 : .5) && rock.c<= (rock.kind==0 ? .8 : 1.6),
            "Rock axes outside contract");
    auto crown=LakeTerrain::sample(rock.x,rock.y);
    require(near(crown.bed,rock.z0+rock.c,1e-8),"Rock crown must raise the ground");
    require(crown.cover==LakeTerrain::Rock,"Rock footprint cover");
    require(std::hypot(rock.x,rock.y)<LakeTerrain::radius-6,"Rock outside inner disc");
    for (const auto& tower : town.towers)
      require(std::hypot(rock.x-tower.x,rock.y-tower.y)>=30,"Rock near tower");
    double routeDistance=std::abs((rock.x+46)*(-15.9)-(rock.y-38.6)*33.6)/std::hypot(33.6,15.9);
    require(routeDistance>=6,"Rock on rolling fruit route");
    require(std::hypot(rock.x,rock.y)>9,"Rock in lake drain");
    // Check every nearby collision vertex against its analytic bed and neighbours.
    int cx=int(std::round((rock.x+110)/.5)), cy=int(std::round((rock.y+110)/.5));
    int reach=int(std::ceil(rock.a/.5))+2;
    const auto& grid=LakeTerrain::heights();
    for (int j=cy-reach;j<=cy+reach;++j) for (int i=cx-reach;i<=cx+reach;++i) {
      int n=j*LakeTerrain::width+i;
      double h=grid[n], x=i*.5-110, y=j*.5-110;
      require(near(h,LakeTerrain::sample(x,y).bed,2e-6),"Collision grid omitted rock geometry");
      double low=1e9,high=-1e9;
      for (int delta : {-1,1,-LakeTerrain::width,LakeTerrain::width}) {
        low=std::min(low,double(grid[n+delta])); high=std::max(high,double(grid[n+delta]));
      }
      require(h-high<.45 && low-h<.45,"One-cell spike or pit near rock");
    }
  }
  require(rockCounts[0]==40 && rockCounts[1]==60,"Expected waterside/hillside rock counts");
  std::cout << "Boulders: " << rockCounts[0] << " waterside, " << rockCounts[1] << " hillside\n";
  constexpr double channels[][5]={{-1,0,6,42,1.6},{-.2,.9797958971132712,3,30,1.1},
      {.64,.7683749084919419,3,33,1.1},{.76,-.6499230723708769,3,35,1.1}};
  for (const auto& river : channels) {
    for (const auto& rock : stones) {
      double t=rock.x*river[0]+rock.y*river[1];
      double lateral=std::abs(-rock.x*river[1]+rock.y*river[0]-1.5*std::sin((t-42)*.075));
      if (t<river[3]-7) continue;
      require(lateral>=river[2],"Rock centre in wet channel");
      if (river[0]==-1 && t<84)
        require(lateral>=13,"Rock in waterfall lip, gorge, pool or outlet");
      if (t>100) require(lateral>river[2]+6,"Rock at river head");
      if (rock.kind==1) require(lateral>river[2]+9,"Hillside boulder on river bank");
    }
    // Core wet width remains open, including the inlet cross-section. Use the
    // triangle normal offset used by seed(), not only the analytic terrain bed.
    for (double t=river[3];t<=106.5;t+=.5) {
      if (river[0]==-1 && t>72 && t<79) continue; // the deliberate waterfall face
      double bend=1.5*std::sin((t-42)*.075);
      double wetWidth=river[0]==-1 && t<73.5 ? 4 : river[2];
      for (double across=-wetWidth+1;across<=wetWidth-1;across+=.5) {
        double x=t*river[0]-(bend+across)*river[1];
        double y=t*river[1]+(bend+across)*river[0];
        auto wet=LakeTerrain::sample(x,y);
        Vec3 normal;
        double floor=LakeTerrain::surfaceAt(x,y,normal);
        require(wet.surface-floor>.1/normal.z(),"Rock blocks river seeding clearance");
      }
    }
  }
  for (double y=-25;y<=25;y+=.5) for (double x=-37;x<=37;x+=.5) {
    if (std::hypot(x/40,y/28)>.9) continue;
    auto wet=LakeTerrain::sample(x,y);
    Vec3 normal;
    double floor=LakeTerrain::surfaceAt(x,y,normal);
    require(wet.surface-floor>.1/normal.z(),"Rock blocks lake seeding clearance");
  }
  for (const auto& inlet : LakeTerrain::inlets()) {
    Vec3 sideways(-inlet.direction.y(),inlet.direction.x(),0), normal;
    for (double across=-inlet.halfWidth;across<=inlet.halfWidth;across+=.25) {
      Vec3 p=inlet.nozzle+across*sideways;
      double floor=LakeTerrain::surfaceAt(p.x(),p.y(),normal);
      // The buried source shoulders already meet the outer nozzle corners.
      // Rocks must leave every nozzle collision cell unchanged, including those
      // shoulders; the flat nozzle core retains its original ~10 cm clearance.
      for (const auto& rock : stones)
        require(std::hypot(p.x()-rock.x,p.y()-rock.y)>rock.a+std::sqrt(2.)*LakeTerrain::cell,
                "Rock affects an inlet collision cell");
      if (std::abs(across)<=1)
        require(p.z()-inlet.radius-floor>.08/normal.z(),"Rock blocks inlet core");
    }
  }
  auto terrainFile=std::filesystem::temp_directory_path()/"fft_test_terrain_rocks.json";
  LakeTerrain::writeMesh(terrainFile.string());
  nlohmann::json terrainData;
  { std::ifstream in(terrainFile); in>>terrainData; }
  require(terrainData["rocks"].size()==stones.size(),"Missing exported rocks");
  for (size_t i=0;i<stones.size();++i) {
    const auto& r=stones[i];
    require(terrainData["rocks"][i]==nlohmann::json::array({r.x,r.y,r.z0,r.a,r.b,r.c,r.yaw,r.kind}),
            "Rock export differs from terrain accessor");
  }
  std::filesystem::remove(terrainFile);
  // Check every box, including timber/timber contacts, in tower coordinates.
  // All bearing faces are horizontal; yaw is removed before testing plan overlap.
  constexpr double slop=1e-4, eps=1e-8;
  size_t brickCount=0, timberCount=0, supportedCount=0, lintelCount=0;
  for (size_t tower=0;tower<town.towers.size();++tower) {
    auto parts=town.partsForTower(tower);
    brickCount+=parts.bricks.size(); timberCount+=parts.timber.size();
    std::vector<Box> all=parts.bricks;
    all.insert(all.end(),parts.timber.begin(),parts.timber.end());
    const auto& t=town.towers[tower];
    Mat inverse=Eigen::AngleAxisd(-t.yaw,Vec3::UnitZ()).toRotationMatrix();
    std::vector<Vec3> lo,hi;
    std::vector<bool> supported;
    for (const auto& part : all) {
      require(near(part.rotation.x(),0) && near(part.rotation.y(),0),
              "Bearing faces must be horizontal");
      Vec3 centre=inverse*(part.centre-Vec3(t.x,t.y,t.z));
      Vec3 half=(inverse*rotation(part)).cwiseAbs()*part.size/2;
      lo.push_back(centre-half); hi.push_back(centre+half);
      require(lo.back().z()>=-slop-eps,"Part penetrates ground");
      supported.push_back(std::abs(lo.back().z()+slop)<eps);
    }
    std::map<std::tuple<int,int,int>,std::vector<size_t>> cells;
    for (size_t i=0;i<all.size();++i) {
      Eigen::Vector3i first=(lo[i].array()-eps).floor().cast<int>();
      Eigen::Vector3i last=(hi[i].array()+eps).floor().cast<int>();
      std::unordered_set<size_t> checked;
      for (int z=first.z();z<=last.z();++z) for (int y=first.y();y<=last.y();++y)
        for (int x=first.x();x<=last.x();++x) {
          auto& bucket=cells[{x,y,z}];
          for (size_t j : bucket) if (checked.insert(j).second) {
            Vec3 intersection=hi[i].cwiseMin(hi[j])-lo[i].cwiseMax(lo[j]);
            require(intersection.minCoeff()<=slop+eps,"Parts overlap beyond SLOP");
            if (intersection.x()>eps && intersection.y()>eps) {
              // A supporting top may overlap the bottom by SLOP, with no gap.
              double gapI=lo[i].z()-hi[j].z(), gapJ=lo[j].z()-hi[i].z();
              if (gapI>=-slop-eps && gapI<=eps) supported[i]=true;
              if (gapJ>=-slop-eps && gapJ<=eps) supported[j]=true;
            }
          }
          bucket.push_back(i);
        }
    }
    for (bool rests : supported) {
      require(rests,"Part has no ground/brick/timber support within 2e-4 m");
      ++supportedCount;
    }
    // Measure actual brick contact under each lintel end, excluding head joints.
    for (size_t i=parts.bricks.size();i<all.size();++i) {
      Vec3 size=hi[i]-lo[i];
      if (!near(size.z(),.16) || !near(std::max(size.x(),size.y()),4.0)) continue;
      int axis=size.x()>size.y() ? 0 : 1, cross=1-axis;
      double bearing[2]={0,0};
      for (size_t j=0;j<parts.bricks.size();++j) {
        if (std::abs(lo[i].z()-hi[j].z()+slop)>eps ||
            std::min(hi[i][cross],hi[j][cross])-std::max(lo[i][cross],lo[j][cross])<=eps)
          continue;
        bearing[0]+=std::max(0.,std::min(-1.66,hi[j][axis])-std::max(lo[i][axis],lo[j][axis]));
        bearing[1]+=std::max(0.,std::min(hi[i][axis],hi[j][axis])-std::max(1.66,lo[j][axis]));
      }
      require(bearing[0]>=.3-eps && bearing[1]>=.3-eps,"Lintel lacks 0.3 m bearing at both ends");
      ++lintelCount;
    }
  }
  require(brickCount==town.bricks.size() && timberCount==town.timber.size(),"Tower filter lost parts");
  size_t sections=0;
  for (const auto& t : town.towers) sections+=t.sections;
  require(lintelCount==4*sections,"Missing lintels");
  bool rejected=false;
  try { town.partsForTower(town.towers.size()); } catch (const std::out_of_range&) { rejected=true; }
  require(rejected,"Invalid tower index must be rejected");
  std::cout << "Support: " << supportedCount << " parts; overlaps <= SLOP; lintel bearing: "
            << lintelCount << " passed\n";
  auto file=std::filesystem::temp_directory_path()/"fft_test_towers.json";
  town.write(file.string());
  nlohmann::json data;
  { std::ifstream in(file); in>>data; }
  require(data["towers"].size()==7 && data["bricks"].size()==7*town.bricks.size() &&
          data["timber"].size()==9*town.timber.size(),"Incorrect JSON layout");
  for (size_t i=0;i<town.bricks.size();++i)
    require(near(data["bricks"][7*i].get<double>(),town.bricks[i].centre.x(),.000051),"Export precision");
  std::cout << "Bricks: " << town.bricks.size() << ", timber: " << town.timber.size()
            << ", JSON bytes: " << std::filesystem::file_size(file) << '\n';
  std::filesystem::remove(file);
  // Physical towers: "towers": true adds every part as a box of its tower's bond group.
  {
    Scene scene=parseScene(nlohmann::json::parse(
        R"({"schema_version":1,"terrain":"four_rivers_v1","towers":true,"settings":{"bond_strength":1e4},"bodies":[]})"));
    require(scene.bodies.size()==town.bricks.size()+town.timber.size(),"Every tower part is a body");
    require(scene.bodies.front().bond_group=="tower0" && scene.bodies.back().bond_group=="tower6",
            "Tower parts are bonded per tower");
  }
  // Terrain contact: a box dropped on the showcase terrain comes to rest on its collision mesh,
  // on a tower pad and on a 20 degree slope (placed along the slope; static friction holds it).
  // Use the clear slope at y=57; the old y=55 fixture now meets a sculpted boulder.
  for (Vec3 at : {Vec3(-60,-38,0), Vec3(-43,57,0)}) {
    Scene s;
    s.lakeTerrain=true, s.timestep=1./240, s.solver_iterations=10;
    Vec3 n;
    Body b;
    b.id="box", b.shape="box", b.size=Vec3(.5,.5,.5), b.mass=100, b.friction=.6, b.static_friction=.8;
    double h=LakeTerrain::surfaceAt(at.x(),at.y(),n);
    b.rotation=Eigen::Quaterniond::FromTwoVectors(Vec3::UnitZ(),n);
    b.position=Vec3(at.x(),at.y(),h)+.27*n;
    s.bodies.push_back(b);
    Vec3 start=b.position;
    RigidBodySolver solver;
    for (int k=0;k<480;++k) solver.step(s,s.timestep);
    const Body& r=s.bodies[0];
    double deepest=-1, nearest=1;
    for (int c=0;c<8;++c) {
      Vec3 p=r.position+r.rotation*Vec3((c&1)?.25:-.25,(c&2)?.25:-.25,(c&4)?.25:-.25);
      double gap=p.z()-LakeTerrain::surfaceAt(p.x(),p.y(),n);
      deepest=std::max(deepest,-gap), nearest=std::min(nearest,gap);
    }
    std::cout << "Box on terrain at " << at.x() << ", " << at.y() << ": slope normal z " << n.z()
              << ", deepest corner " << deepest << " m, speed " << r.velocity.norm() << " m/s, moved "
              << (r.position-start).norm() << " m" << std::endl;
    require(deepest<.005 && nearest<.005,"A box rests on the terrain surface");
    require(r.velocity.norm()<.01 && (r.position-start).norm()<.03,"A box on the terrain stays put");
  }
  // Optional static showcase export: never constructs or steps a simulation.
  if (argc==3) {
    auto scene=loadScene(argv[1]);
    std::filesystem::create_directories(argv[2]);
    writeRun(scene,animationJson(scene,"all",nlohmann::json::array({snapshot(scene,1)})),argv[2]);
    bool physical=!scene.bodies.empty() && scene.bodies.back().bond_group.rfind("tower",0)==0;
    require(physical || std::filesystem::exists(std::filesystem::path(argv[2])/"towers.json"),"Run omitted towers");
  }
  for (const auto& t : town.towers)
    std::cout << t.x << ", " << t.y << ", base " << t.z << ", height " << t.height << '\n';
}
