#pragma once
#include "fft/model/Body.hpp"
#include <vector>
namespace fft {
// One point where two bodies touch: `normal` points from the first body towards the second,
// `depth` (m) is how far they overlap along it.
struct ContactPoint {
  Vec3 point, normal;
  double depth;
};

// Contact points of two boxes (empty if they do not overlap), found with the separating axis
// test (15 axes: 3 face normals of each box and the 9 cross products of their edges):
//  - a face is the axis of least overlap: the face of the other box that faces it is clipped
//    to the reference face's rectangle (Sutherland-Hodgman) and every clipped vertex below
//    the reference face is a contact (up to 8, typically the 4 corners of a resting brick);
//  - an edge pair is the axis: one contact at the closest points of the two edges.
std::vector<ContactPoint> boxBoxContacts(const Body& a, const Body& b);
}
