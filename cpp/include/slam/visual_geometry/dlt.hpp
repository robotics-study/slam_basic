#pragma once

// Direct linear transformation: a projective map from point pairs, as the null vector of a
// homogeneous linear system. C++ mirror of python/slam/visual_geometry/dlt.py, same
// operation order.
//
// Each pair (p, q) of a plane gives two equations that are linear in the entries of the
// homography H with q ~ H p. The coordinates are first shifted and scaled (Hartley, PAMI
// 19(6), 1997), because the columns of the system would otherwise differ by orders of
// magnitude.

#include <vector>

#include "slam/core/types.hpp"

namespace slam::visual_geometry {

// Any 3x3 matrix, row-major: homographies, essential and fundamental matrices.
using Mat3 = core::Rotation;

// The similarity x -> s (x - m).
struct Similarity {
  double s = 1.0;
  double mx = 0.0;
  double my = 0.0;
};

// Moves the centroid to the origin and makes the mean distance from it sqrt(2).
Similarity normalizing_transform(const std::vector<core::Point>& points);
std::vector<core::Point> normalized(const std::vector<core::Point>& points, const Similarity& t);
Mat3 similarity_matrix(const Similarity& t);
// The representative of a homogeneous matrix with Frobenius norm 1.
Mat3 unit_norm(const Mat3& m);
// The point H p in inhomogeneous coordinates.
core::Point transfer(const Mat3& h, const core::Point& p);

// H with target ~ H source from at least four pairs, no three collinear. Minimizes the
// algebraic error; unit Frobenius norm, positive depth at the first point.
Mat3 homography(const std::vector<core::Point>& source, const std::vector<core::Point>& target);

}  // namespace slam::visual_geometry
