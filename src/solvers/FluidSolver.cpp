#include "fft/solvers/FluidSolver.hpp"
#include <stdexcept>
namespace fft {
// TODO Position Based Fluids (Macklin & Mueller 2013): particles, neighbour search,
// density constraints, viscosity, fixed basin. Fails loudly until implemented.
void FluidSolver::step(Scene&, double) const {
  throw std::runtime_error("FluidSolver is not implemented yet");
}
}
