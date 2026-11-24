#include "fft/solvers/BoxContact.hpp"
#include <algorithm>
#include <cmath>
namespace fft {
namespace {
// Keeps the part of the polygon where (p - centre) . axis <= limit.
std::vector<Vec3> clip(const std::vector<Vec3>& polygon, const Vec3& centre, const Vec3& axis, double limit) {
  std::vector<Vec3> kept;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const Vec3 &p = polygon[i], &q = polygon[(i + 1) % polygon.size()];
    double dp = (p - centre).dot(axis) - limit, dq = (q - centre).dot(axis) - limit;
    if (dp <= 0) kept.push_back(p);
    if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) kept.push_back(p + dp / (dp - dq) * (q - p));  // edge crosses the plane
  }
  return kept;
}

// Half-length of the box's projection onto a unit axis.
double projectedRadius(const Eigen::Matrix3d& R, const Vec3& half, const Vec3& axis) {
  return half.x() * std::abs(R.col(0).dot(axis)) + half.y() * std::abs(R.col(1).dot(axis)) + half.z() * std::abs(R.col(2).dot(axis));
}
}  // namespace

std::vector<ContactPoint> boxBoxContacts(const Body& a, const Body& b) {
  const Eigen::Matrix3d Ra = a.rotation.toRotationMatrix(), Rb = b.rotation.toRotationMatrix();
  const Vec3 ha = a.size / 2, hb = b.size / 2, d = b.position - a.position;

  // Separating axis test. Axis kinds: 0-2 faces of a, 3-5 faces of b, 6-14 edge pairs.
  double best = 1e300;
  int bestKind = -1;
  Vec3 n;
  auto test = [&](Vec3 axis, int kind) {
    double length = axis.norm();
    if (length < 1e-6) return true;  // parallel edges: no new axis
    axis /= length;
    double overlap = projectedRadius(Ra, ha, axis) + projectedRadius(Rb, hb, axis) - std::abs(d.dot(axis));
    if (overlap < 0) return false;  // separated
    // Prefer faces: an edge axis must be clearly better (stable resting contacts).
    if (kind >= 6 ? overlap < .95 * best - 1e-4 : overlap < best) {
      best = overlap, bestKind = kind;
      n = d.dot(axis) < 0 ? Vec3(-axis) : axis;  // from a towards b
    }
    return true;
  };
  for (int i = 0; i < 3; ++i)
    if (!test(Ra.col(i), i) || !test(Rb.col(i), 3 + i)) return {};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      if (!test(Ra.col(i).cross(Rb.col(j)), 6 + 3 * i + j)) return {};

  std::vector<ContactPoint> contacts;
  if (bestKind >= 6) {  // edge-edge: closest points of the two touching edges
    int i = (bestKind - 6) / 3, j = (bestKind - 6) % 3;
    Vec3 pa = a.position, pb = b.position;
    for (int k = 0; k < 3; ++k) {  // centres of the edges that point most towards the other box
      if (k != i) pa += (Ra.col(k).dot(n) > 0 ? 1 : -1) * ha[k] * Ra.col(k);
      if (k != j) pb -= (Rb.col(k).dot(n) > 0 ? 1 : -1) * hb[k] * Rb.col(k);
    }
    Vec3 ea = Ra.col(i), eb = Rb.col(j), w = pa - pb;
    double c = ea.dot(eb), denominator = 1 - c * c;
    double s = std::clamp((c * eb.dot(w) - ea.dot(w)) / denominator, -ha[i], ha[i]);
    double t = std::clamp((eb.dot(w) + c * s), -hb[j], hb[j]);
    contacts.push_back({(pa + s * ea + pb + t * eb) / 2, n, best});
    return contacts;
  }

  // Face: the reference box owns the face, the incident box touches it.
  bool aIsReference = bestKind < 3;
  const Body& ref = aIsReference ? a : b;
  const Body& inc = aIsReference ? b : a;
  const Eigen::Matrix3d& Rr = aIsReference ? Ra : Rb;
  const Eigen::Matrix3d& Ri = aIsReference ? Rb : Ra;
  const Vec3 hr = aIsReference ? ha : hb, hi = aIsReference ? hb : ha;
  const Vec3 out = aIsReference ? n : Vec3(-n);  // reference face normal, towards the incident box
  int axis = bestKind % 3;
  Vec3 faceCentre = ref.position + hr[axis] * out;

  // Incident face: the face of the other box most opposed to the reference normal.
  int k = 0;
  for (int m = 1; m < 3; ++m)
    if (std::abs(Ri.col(m).dot(out)) > std::abs(Ri.col(k).dot(out))) k = m;
  Vec3 incidentNormal = Ri.col(k) * (Ri.col(k).dot(out) > 0 ? -1.0 : 1.0);
  Vec3 centre = inc.position + hi[k] * incidentNormal;
  int u = (k + 1) % 3, v = (k + 2) % 3;
  std::vector<Vec3> polygon;
  for (double su : {-1.0, 1.0})
    for (double sv : {-1.0, 1.0}) polygon.push_back(centre + su * hi[u] * Ri.col(u) + su * sv * hi[v] * Ri.col(v));

  // Clip it to the reference face's four side planes, keep the points below the face.
  for (int m = 1; m < 3; ++m) {
    const Vec3 side = Rr.col((axis + m) % 3);
    double half = hr[(axis + m) % 3];
    polygon = clip(polygon, ref.position, side, half);
    polygon = clip(polygon, ref.position, -side, half);
  }
  for (const Vec3& p : polygon) {
    double separation = (p - faceCentre).dot(out);
    if (separation < 0) contacts.push_back({p - separation / 2 * out, n, -separation});  // midway between the faces
  }
  return contacts;
}
}
