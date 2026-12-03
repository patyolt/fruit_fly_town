#pragma once
#include "fft/model/Scene.hpp"
#include <vector>
namespace fft {
// Breakable mortar bonds between boxes of the same Body::bond_group (Scene::bond_strength > 0).
// Bonded parts move as one rigid cluster: the RigidBodySolver steps one proxy body per cluster
// (mass, centre of mass and inertia of all its parts) and places the parts from it, so a whole
// brick tower is one stiff body instead of a tall stack of loose bricks. Contacts inside a
// cluster are skipped. A bond breaks
//  - under an impact: a part pushed (contact impulse from outside its cluster) in a direction no
//    bonded neighbour can take in compression, harder than its bonds hold (strength x bonds),
//  - under its load: the weight of each part flows along the bonds towards whatever carries the
//    cluster (parts pressed on by the ground or another body); down a bond it is compression
//    (never breaks), sideways or upwards it is shear/tension, which breaks the bond above
//    bond_strength. A part over a hole thus hands its load sideways until the bonds tear.
// Broken bonds split the cluster (its pieces keep their velocities); the parts of a piece with
// no bonds left are ordinary rigid bodies again. docs/RIGID_BODY.md, section 10.
class BondNetwork {
 public:
  // Start of a step: find the bonds the first time, rebuild the clusters after breaks, run
  // the load check, and place every part from its cluster's proxy.
  void prepare(Scene& s, double dt);
  // After the velocity solve. impact[i]: the impulse body i received this step in collisions
  // (contacts that approached faster than the bounce speed) from outside its cluster; breaks
  // bonds of hit parts. supported[i]: something outside its cluster (the ground, another body)
  // holds it up; such parts carry their cluster's load.
  // Returns true if an impact broke bonds (the step should be solved again with them broken).
  bool observe(const Scene& s, const std::vector<Vec3>& impact, const std::vector<char>& supported, double dt);
  // After the proxies moved: parts follow their cluster (pose and velocity).
  void placeParts(Scene& s) const;

  int clusterOf(int body) const { return body < int(cluster.size()) ? cluster[body] : -1; }
  Body& proxy(int c) { return clusters[c].proxy; }
  const std::vector<int>& members(int c) const { return clusters[c].members; }
  int clusterCount() const { return int(clusters.size()); }
  int intactBonds() const;
  // Broad phase: the world bounding box of cluster c, and the members whose boxes may overlap
  // the world box [lo, hi] (from a grid of the parts in the cluster's frame), appended to out.
  void bounds(int c, Vec3& lo, Vec3& hi) const;
  void membersNear(int c, const Vec3& lo, const Vec3& hi, std::vector<int>& out) const;
  void reset() { *this = BondNetwork(); }

 private:
  struct Bond {
    int a, b;
    Vec3 normal;  // in a's frame, from a towards b (the face they share)
    bool intact = true;
  };
  struct Cluster {
    Body proxy;
    std::vector<int> members;
    std::vector<Vec3> offset;                  // member centre in the proxy's frame
    std::vector<Eigen::Quaterniond> rotation;  // member rotation relative to the proxy
    Vec3 lo, hi;                               // bounds of the parts in the proxy's frame
    Eigen::Vector3i dims;                      // grid of the parts over [lo, hi], kCell cells:
    std::vector<std::vector<int>> cells;       // indices into members
  };
  bool found = false, dirty = true;
  int stepsSinceLoadCheck = 0;
  std::vector<Bond> bonds;
  std::vector<std::vector<int>> bondsOf;  // per body: indices into bonds
  std::vector<int> cluster;               // per body: cluster index, -1 = free
  std::vector<Cluster> clusters;
  std::vector<char> supported;            // per body, last step: carries its cluster's load

  void findBonds(const Scene& s);
  void buildClusters(Scene& s);
  void checkLoads(const Scene& s);
  void breakBond(int k) { if (bonds[k].intact) bonds[k].intact = false, dirty = true; }
  Vec3 worldNormal(const Scene& s, const Bond& bond, int from) const;
};
}
