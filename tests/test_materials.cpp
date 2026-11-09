#include "check.hpp"
#include <limits>
#include "fft/materials/RigidMaterial.hpp"
#include "fft/materials/FluidMaterial.hpp"
#include "fft/materials/DeformableMaterial.hpp"
int main() {
 fft::RigidMaterial r; fft::FluidMaterial f; fft::DeformableMaterial d;
 require(r.valid() && f.valid() && d.valid(),"Invalid material defaults");
 r.density=-1; f.smoothing_radius=0; d.stiffness=-1;
 require(!r.valid() && !f.valid() && !d.valid(),"Nonphysical materials accepted");
 r.density=std::numeric_limits<double>::infinity(); require(!r.valid(),"Infinite density accepted");
}
