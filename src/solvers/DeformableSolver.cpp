#include "fft/solvers/DeformableSolver.hpp"
#include <stdexcept>
namespace fft {
// TODO mass-spring or Projective Dynamics: vertices, connectivity, elastic forces.
// Fails loudly until implemented.
void DeformableSolver::step(Scene&, double) const {
  throw std::runtime_error("DeformableSolver is not implemented yet");
}
}
