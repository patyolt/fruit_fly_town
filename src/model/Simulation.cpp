#include "fft/model/Simulation.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
#include "fft/solvers/FluidSolver.hpp"
#include "fft/solvers/DeformableSolver.hpp"
#include "fft/agents/FlyController.hpp"
#include "fft/interactions/FruitInteraction.hpp"
#include <algorithm>
#include <stdexcept>
namespace fft {
Simulation::Simulation(Scene s,std::string module):world(std::move(s)),module_(std::move(module)) {
  world.validate();
  if(module_!="all" && module_!="rigid" && module_!="fly" && module_!="fruit" && module_!="fluid" && module_!="deformable") throw std::runtime_error("Unknown simulation module");
  if(world.enable_fluid || module_=="fluid") FluidSolver{}.step(world,0);
  if(world.enable_deformable || module_=="deformable") DeformableSolver{}.step(world,0);
}
void Simulation::advance(double duration) {
  if(!std::isfinite(duration) || duration<=0 || duration>10) throw std::runtime_error("Invalid advance duration");
  for(double t=0;t<duration-1e-12;) {
    double dt=std::min(world.timestep,duration-t);
    if((module_=="all" || module_=="fly") && world.enable_fly) FlyController{}.step(world,dt);
    RigidBodySolver{}.step(world,dt);
    if((module_=="all" || module_=="fruit") && world.enable_biting) FruitInteraction{}.step(world,dt);
    t+=dt;
  }
}
}
