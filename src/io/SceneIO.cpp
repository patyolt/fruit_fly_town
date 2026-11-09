#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <fstream>
#include <filesystem>
#include <stdexcept>
namespace fft {
namespace {
Vec3 vector(const nlohmann::json& j) { if(!j.is_array() || j.size()!=3) throw std::runtime_error("Expected vector of three numbers"); return {j.at(0).get<double>(),j.at(1).get<double>(),j.at(2).get<double>()}; }
}
Scene parseScene(const nlohmann::json& j) {
  Scene s; s.schema_version=j.at("schema_version");
  auto p=j.value("settings",nlohmann::json::object());
  s.frames=p.value("frames",120); s.fps=p.value("fps",30); s.timestep=p.value("timestep",1./120); s.ground_z=p.value("ground_z",0.); s.solver_iterations=p.value("solver_iterations",8);
  s.gravity=vector(p.value("gravity",nlohmann::json::array({0,0,-9.81})));
  s.enable_fly=p.value("enable_fly",true); s.enable_biting=p.value("enable_biting",true); s.enable_fluid=p.value("enable_fluid",false); s.enable_deformable=p.value("enable_deformable",false);
  s.fly_force=p.value("fly_force",2.); s.bite_rate=p.value("bite_rate",.06); s.bite_distance=p.value("bite_distance",.15);
  if(j.contains("physical_materials")) for(const auto& [name,m]:j.at("physical_materials").items()) {
    const std::string type=m.value("type","RIGID");
    if(type=="RIGID") { RigidMaterial v; v.density=m.value("density",700.); v.friction=m.value("friction",.5); v.restitution=m.value("restitution",.2); s.materials[name]=v; }
    else if(type=="FLUID") { FluidMaterial v; v.rest_density=m.value("density",1000.); v.viscosity=m.value("viscosity",.01); v.smoothing_radius=m.value("smoothing_radius",.1); s.materials[name]=v; }
    else if(type=="DEFORMABLE") { DeformableMaterial v; v.density=m.value("density",1000.); v.stiffness=m.value("stiffness",1000.); v.damping=m.value("damping",.1); s.materials[name]=v; }
    else throw std::runtime_error("Unknown physical material type: "+type);
  }
  for(const auto& o:j.at("bodies")) {
    Body b; b.material=o.value("material",std::string{}); b.id=o.at("id"); b.name=o.value("name",b.id); b.kind=o.value("kind","rigid"); b.shape=o.value("shape","sphere");
    b.position=vector(o.at("position")); b.velocity=vector(o.value("velocity",nlohmann::json::array({0,0,0}))); b.angular_velocity=vector(o.value("angular_velocity",nlohmann::json::array({0,0,0}))); b.size=vector(o.value("size",nlohmann::json::array({1,1,1})));
    auto q=o.value("rotation",nlohmann::json::array({1,0,0,0}));
    if(q.size()!=4) throw std::runtime_error("Rotation must contain w,x,y,z");
    b.rotation=Eigen::Quaterniond(q.at(0).get<double>(),q.at(1).get<double>(),q.at(2).get<double>(),q.at(3).get<double>());
    b.mass=o.value("mass",1.); b.radius=o.value("radius",.25); b.friction=o.value("friction",.5); b.restitution=o.value("restitution",.2); b.fixed=o.value("fixed",false);
    if(!b.material.empty() && s.materials.contains(b.material)) {
      s.enable_fluid |= std::holds_alternative<FluidMaterial>(s.materials.at(b.material));
      s.enable_deformable |= std::holds_alternative<DeformableMaterial>(s.materials.at(b.material));
    }
    s.bodies.push_back(b);
  }
  s.validate(); for(auto& b:s.bodies) b.rotation.normalize(); return s;
}
Scene loadScene(const std::string& path) { std::ifstream f(path); if(!f) throw std::runtime_error("Cannot read scene: "+path); nlohmann::json j; f>>j; return parseScene(j); }
nlohmann::json snapshot(const Scene& s,int frame) {
  nlohmann::json bodies=nlohmann::json::array();
  for(const auto& b:s.bodies) bodies.push_back({{"id",b.id},{"position",{b.position.x(),b.position.y(),b.position.z()}},{"rotation",{b.rotation.w(),b.rotation.x(),b.rotation.y(),b.rotation.z()}},{"radius",b.radius},{"mass",b.mass}});
  return {{"frame",frame},{"bodies",bodies}};
}
void simulateToFile(const std::string& scene,const std::string& output,const std::string& module) {
  if(std::filesystem::weakly_canonical(scene)==std::filesystem::weakly_canonical(output)) throw std::runtime_error("Scene and cache paths must differ");
  Simulation sim(loadScene(scene),module);
  nlohmann::json result={{"schema_version",1},{"fps",sim.world.fps},{"module",module},{"capabilities",{{"ground_contact",true},{"sphere_sphere",true},{"box_box",false},{"sphere_box",false},{"pbf",false},{"deformable",false}}},{"frames",nlohmann::json::array()}};
  result["frames"].push_back(snapshot(sim.world,1));
  for(int frame=2;frame<=sim.world.frames;++frame) { sim.advance(1./sim.world.fps); result["frames"].push_back(snapshot(sim.world,frame)); }
  auto target=std::filesystem::path(output); if(target.has_parent_path()) std::filesystem::create_directories(target.parent_path());
  auto temporary=target; temporary+=".tmp";
  { std::ofstream f(temporary); if(!f) throw std::runtime_error("Cannot write cache: "+output); f<<result.dump(); if(!f) throw std::runtime_error("Cache write failed"); }
  std::filesystem::rename(temporary,target);
}
}
