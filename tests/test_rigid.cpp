#include "check.hpp"
#include "fft/solvers/RigidBodySolver.hpp"
int main() {
  fft::Scene s; fft::Body b; b.id="ball"; b.position={0,0,2}; b.radius=.5; b.restitution=0; s.bodies.push_back(b);
  for(int i=0;i<1200;++i) fft::RigidBodySolver{}.step(s,1./240);
  require(near(s.bodies[0].position.z(),.5,1e-5),"Ground penetration or floating");
  require(s.bodies[0].velocity.norm()<.05,"Resting sphere must settle");
  s.gravity.setZero(); s.bodies[0].position.z()=.49; s.bodies[0].velocity.z()=-2; s.bodies[0].restitution=.5;
  fft::RigidBodySolver{}.step(s,.001); require(near(s.bodies[0].velocity.z(),1),"Restitution failed");
  s.ground_z=-100; s.bodies[0].position={-.49,0,0}; s.bodies[0].velocity={1,0,0}; s.bodies[0].restitution=1;
  b=s.bodies[0]; b.id="second"; b.position={.49,0,0}; b.velocity={-1,0,0}; s.bodies.push_back(b);
  fft::RigidBodySolver{}.step(s,.001);
  require(near(s.bodies[0].velocity.x(),-1) && near(s.bodies[1].velocity.x(),1),"Elastic equal-mass collision failed");
  require((s.bodies[0].mass*s.bodies[0].velocity+s.bodies[1].mass*s.bodies[1].velocity).norm()<1e-8,"Momentum not conserved");
}
