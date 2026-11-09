#include "fft/solvers/FluidSolver.hpp"
#include <stdexcept>
namespace fft {
void FluidSolver::step(Scene&, double) const {
  // Extension contract: Position Based Fluids: density constraints, neighbour search, viscosity, fixed basin.
  // Fail explicitly so a scaffold is never mistaken for a physically validated solver.
  throw std::runtime_error("FluidSolver is an extension scaffold, not implemented yet");
}
}
