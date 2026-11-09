#include "fft/solvers/RigidBodySolver.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {
void impulse(Body& b,const Vec3& r,const Vec3& j) {
  b.velocity+=b.inverseMass()*j;
  b.angular_velocity+=b.inverseInertia()*r.cross(j);
}
}
void RigidBodySolver::step(Scene& s,double dt) const {
  for(auto& b:s.bodies) {
    if(b.fixed) continue;
    b.velocity+=s.gravity*dt;
    b.position+=b.velocity*dt;
    double speed=b.angular_velocity.norm();
    if(speed>1e-12) b.rotation=(Eigen::Quaterniond(Eigen::AngleAxisd(speed*dt,b.angular_velocity/speed))*b.rotation).normalized();
    // Ground-only baseline: boxes use the lowest transformed corner as contact.
    Vec3 r(0,0,-b.radius);
    if(b.shape=="box") {
      auto R=b.rotation.toRotationMatrix();
      Vec3 local;
      for(int k=0;k<3;++k) local[k]=(R(2,k)>=0 ? -1 : 1)*b.size[k]/2;
      r=R*local;
    }
    double penetration=s.ground_z-(b.position.z()+r.z());
    if(penetration<=0) continue;
    b.position.z()+=penetration;
    Vec3 n=Vec3::UnitZ(), contact_v=b.velocity+b.angular_velocity.cross(r);
    double vn=contact_v.dot(n);
    if(vn<0) {
      double denom=b.inverseMass()+n.dot((b.inverseInertia()*r.cross(n)).cross(r));
      double j=-(1+(vn<-.2 ? b.restitution : 0))*vn/denom;
      impulse(b,r,j*n);
      Vec3 v=b.velocity+b.angular_velocity.cross(r), tangent=v-v.dot(n)*n;
      double speed_t=tangent.norm();
      if(speed_t>1e-10) {
        tangent/=speed_t;
        double td=b.inverseMass()+tangent.dot((b.inverseInertia()*r.cross(tangent)).cross(r));
        impulse(b,r,-std::min(b.friction*j,speed_t/td)*tangent);
      }
    }
  }
  // Sphere/sphere normal impulses. Persistent manifolds and box contacts are the first project milestone.
  for(int iteration=0;iteration<s.solver_iterations;++iteration) {
    for(size_t i=0;i<s.bodies.size();++i) for(size_t k=i+1;k<s.bodies.size();++k) {
      auto& a=s.bodies[i]; auto& b=s.bodies[k];
      if(a.shape!="sphere" || b.shape!="sphere") continue;
      double im=a.inverseMass()+b.inverseMass(); if(im==0) continue;
      Vec3 d=b.position-a.position; double dist=d.norm(), overlap=a.radius+b.radius-dist;
      if(overlap<=0) continue;
      Vec3 n=dist>1e-9 ? Vec3(d/dist) : Vec3::UnitX();
      a.position-=n*(std::max(0.,overlap-1e-5)*a.inverseMass()/im);
      b.position+=n*(std::max(0.,overlap-1e-5)*b.inverseMass()/im);
      double vn=(b.velocity-a.velocity).dot(n);
      if(vn<0) { double j=-(1+std::min(a.restitution,b.restitution))*vn/im; a.velocity-=a.inverseMass()*j*n; b.velocity+=b.inverseMass()*j*n; }
    }
  }
}
}
