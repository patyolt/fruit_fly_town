#pragma once
#include "fft/materials/DeformableMaterial.hpp"
#include "fft/model/TetMesh.hpp"
#include <vector>
namespace fft {
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6x12d = Eigen::Matrix<double, 6, 12>;

// One deformable object: a tetrahedral mesh (linear tets), its current vertex positions and
// velocities, lumped vertex masses, and the plastic state of every tet. Stepped by
// DeformableSolver; contacts by DeformableContact; water by FluidSolver.
//
// Strains are small-strain (Cauchy) strains in Voigt order (xx, yy, zz, 2xy, 2yz, 2zx),
// measured in the tet's rotated frame (corotational): u = R^T x - X for the tet's four
// vertices, eps = B u, where R is the rotation of the polar decomposition of the
// deformation gradient F = D_s D_m^-1.
class DeformableBody {
 public:
  DeformableBody(const TetMesh& mesh, const DeformableMaterial& material);

  // Current state (world space)
  std::vector<Vec3> x, v;

  // Plastic state per tet: plastic strain (Voigt) and accumulated equivalent plastic strain.
  std::vector<Vector6d> plasticStrain;
  std::vector<double> equivalentPlasticStrain;

  const TetMesh& mesh() const { return restMesh; }
  const DeformableMaterial& material() const { return mat; }
  void setMaterial(const DeformableMaterial& material);  // also recomputes the masses (density)
  void resetPlasticity();

  // Rest geometry per tet
  const Eigen::Matrix3d& restInverse(size_t tet) const { return dmInverse[tet]; }  // D_m^-1
  double restVolume(size_t tet) const { return restVolumes[tet]; }
  const Matrix6x12d& strainMatrix(size_t tet) const { return strainB[tet]; }       // B
  Eigen::Matrix<double, 6, 6> elasticityMatrix() const;                            // Voigt Hooke matrix
  const std::vector<double>& masses() const { return mass; }

  // Deformation of tet t at the current positions
  Eigen::Matrix3d deformationGradient(size_t tet) const;  // F = D_s D_m^-1
  Eigen::Matrix3d rotation(size_t tet) const;              // R of F = R S (never a reflection)
  Vector6d strain(size_t tet) const;                       // corotated total strain
  Vector6d stress(size_t tet) const;                       // E (strain - plastic strain), Pa
  double vonMises(size_t tet) const;                       // equivalent stress, Pa

  // Moving the whole body
  void translate(const Vec3& offset);
  // Shrinks or grows the body by `factor` (e.g. a fruit being eaten): the rest shape about its
  // centroid and the current shape about the centre of mass; masses follow (same density).
  void scale(double factor);
  void setVelocity(const Vec3& velocity);

  // Diagnostics
  double totalMass() const;
  Vec3 centreOfMass() const;
  Vec3 momentum() const;
  double kineticEnergy() const;
  double elasticEnergy() const;                     // J, 1/2 V eps_e : E eps_e summed over tets
  double gravityEnergy(const Vec3& gravity) const;  // J, -m g . x (zero at the origin)
  double volume() const;                            // current volume, m^3
  double maxPlasticStrain() const;                  // largest equivalent plastic strain
  double extent(int axis) const;                    // max - min of a vertex coordinate
  double minCoordinate(int axis) const;
  double maxCoordinate(int axis) const;

 private:
  void computeMasses();
  TetMesh restMesh;
  DeformableMaterial mat;
  std::vector<Eigen::Matrix3d> dmInverse;
  std::vector<double> restVolumes;
  std::vector<Matrix6x12d> strainB;
  std::vector<double> mass;
};
}
