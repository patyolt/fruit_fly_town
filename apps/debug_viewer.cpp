#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
#include <polyscope/polyscope.h>
#include <polyscope/point_cloud.h>
#include <polyscope/surface_mesh.h>
#include <imgui.h>
#include <iostream>
#include <cstdlib>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
namespace {
Eigen::MatrixXd vertices(const fft::Body& b) {
  Eigen::MatrixXd v(8,3);
  for(int i=0;i<8;++i) { fft::Vec3 p((i&1)?1:-1,(i&2)?1:-1,(i&4)?1:-1); p=p.cwiseProduct(b.size)/2; v.row(i)=(b.position+b.rotation*p).transpose(); }
  return v;
}
Eigen::MatrixXi faces() { Eigen::MatrixXi f(12,3); f<<0,2,3,0,3,1,4,5,7,4,7,6,0,1,5,0,5,4,2,6,7,2,7,3,0,4,6,0,6,2,1,3,7,1,7,5; return f; }
}
int main(int argc,char** argv) {
  if(argc!=2) { std::cerr<<"Usage: fft_debug scene.json\n"; return 2; }
  try {
    auto initial=fft::loadScene(argv[1]); fft::Simulation sim(initial);
    polyscope::options::programName="Fruit Fly Town — PBS26 debug viewer";
    polyscope::view::upDir=polyscope::UpDir::ZUp;
#if defined(__linux__)
    if(std::getenv("WSL_DISTRO_NAME")) {
      setenv("GALLIUM_DRIVER","d3d12",0);
      setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME","NVIDIA",0);
      glfwInitHint(GLFW_PLATFORM,GLFW_PLATFORM_X11);
    }
#endif
    polyscope::init();
    for(const auto& b:sim.world.bodies) {
      if(b.shape=="box") polyscope::registerSurfaceMesh(b.id,vertices(b),faces());
      else { Eigen::MatrixXd p(1,3); p.row(0)=b.position.transpose(); auto* cloud=polyscope::registerPointCloud(b.id,p); cloud->setPointRadius(b.radius,false); cloud->setPointColor(b.kind=="fruit" ? glm::vec3(1,.2,.1) : glm::vec3(.2,.5,1)); }
    }
    bool running=false; std::string error;
    polyscope::state::userCallback=[&]() {
      ImGui::TextUnformatted("Fruit Fly Town / solver laboratory");
      ImGui::TextWrapped("Baseline: ground and sphere contacts. Box-box, sphere-box, fluids and deformables are unfinished.");
      ImGui::Checkbox("Simulate",&running); bool step=ImGui::Button("Single fixed step");
      ImGui::SameLine(); if(ImGui::Button("Reset")) sim=fft::Simulation(initial);
      ImGui::SliderInt("Contact iterations",&sim.world.solver_iterations,1,32);
      ImGui::Text("Bodies: %zu",sim.world.bodies.size());
      if(running || step) { try { sim.advance(sim.world.timestep); } catch(const std::exception& e) { error=e.what(); running=false; } }
      if(!error.empty()) ImGui::TextWrapped("%s",error.c_str());
      for(const auto& b:sim.world.bodies) {
        if(b.shape=="box") polyscope::getSurfaceMesh(b.id)->updateVertexPositions(vertices(b));
        else { Eigen::MatrixXd p(1,3); p.row(0)=b.position.transpose(); polyscope::getPointCloud(b.id)->updatePointPositions(p); polyscope::getPointCloud(b.id)->setPointRadius(b.radius,false); }
      }
    };
    polyscope::show();
  } catch(const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
