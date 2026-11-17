#include "fft/materials/HyperelasticMaterial.hpp"
#include <stdexcept>
#include <string>
namespace fft {

namespace {
void validateProny(const std::vector<HyperelasticMaterial::PronyTerm>& terms, const char* which) {
  if (terms.size() > size_t(HyperelasticMaterial::kMaxPronyTerms))
    throw std::runtime_error(std::string("Hyperelastic material: at most 2 ") + which + " Prony terms");
  double sum = 0;
  for (const auto& t : terms) {
    if (!(t.alpha > 0 && t.alpha < 1 && t.tau > 0))
      throw std::runtime_error(std::string("Hyperelastic material: ") + which + " Prony terms need 0 < alpha < 1, tau > 0");
    sum += t.alpha;
  }
  if (!(sum < 1)) throw std::runtime_error(std::string("Hyperelastic material: ") + which + " Prony alphas must sum below 1");
}
}  // namespace

void HyperelasticMaterial::validate(const DeformableMaterial& elastic) const {
  if (!elastic.valid()) throw std::runtime_error("Hyperelastic material: invalid density, E or nu");
  if (model == Model::Polynomial && !(c01 < elastic.lameMu() / 2 && c01 >= 0))
    throw std::runtime_error("Hyperelastic material: polynomial C01 must lie in [0, mu/2)");
  if (model == Model::Polynomial && d2 < 0) throw std::runtime_error("Hyperelastic material: D2 must not be negative");
  if (model == Model::ArrudaBoyce && !(locking_stretch > 1))
    throw std::runtime_error("Hyperelastic material: Arruda-Boyce locking stretch must exceed 1");
  if (model == Model::TransverselyIsotropic && !(fibre_stiffness >= 0 && fibre_direction.norm() > 1e-9))
    throw std::runtime_error("Hyperelastic material: fibre stiffness >= 0 and a fibre direction are needed");
  validateProny(isochoric_relaxation, "isochoric");
  validateProny(volumetric_relaxation, "volumetric");
}

const char* HyperelasticMaterial::name(Model model) {
  switch (model) {
    case Model::Polynomial: return "polynomial";
    case Model::ArrudaBoyce: return "Arruda-Boyce";
    case Model::TransverselyIsotropic: return "transversely isotropic";
    default: return "neo-Hookean";
  }
}
}
