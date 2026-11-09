#include "fft/solvers/DeformableSolver.hpp"
#include <stdexcept>
namespace fft {
void DeformableSolver::step(Scene&, double) const {
  // Extension contract: Mass-spring or Projective Dynamics: vertices, connectivity, elastic forces.
  // Fail explicitly so a scaffold is never mistaken for a physically validated solver.
  throw std::runtime_error("DeformableSolver is an extension scaffold, not implemented yet");
}
}
