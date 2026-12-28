#pragma once

// The relative pose of two cameras from matched points, the page "Epipolar Geometry". C++
// mirror of python/slam/visual_geometry/epipolar_geometry.py, same operation order.
//
// A point with normalized images p and q satisfies q^T E p = 0 with E = [t]_x R, where
// (R, t) maps coordinates of the first camera to the second (Longuet-Higgins, Nature 293,
// 1981). E is estimated linearly from eight pairs after normalization (Hartley, PAMI
// 19(6), 1997), split into four poses, and refined on the Sampson distance. The length of
// t cannot be observed, so every returned translation is a unit vector.

#include <optional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/ransac.hpp"
#include "slam/core/types.hpp"
#include "slam/visual_geometry/dlt.hpp"

namespace slam::visual_geometry {

inline constexpr int kEightPoints = 8;

Mat3 essential_from_pose(const core::Pose3& second_from_first);
// (a, b, c) of the line a x + b y + c = 0 in the second image on which the match of p
// lies. For the line in the first image pass the transpose of e and q.
core::Vec3 epipolar_line(const Mat3& e, const core::Point& p);
// First-order distance of the pair from the nearest pair that satisfies the epipolar
// constraint, in the units of p and q. Signed.
double sampson_distance(const Mat3& e, const core::Point& p, const core::Point& q);

// --- the eight-point algorithm ---

// One row per pair: q^T E p = 0 as a linear equation in the entries of E, row-major.
core::Matrix constraint_rows(const std::vector<core::Point>& p, const std::vector<core::Point>& q);
// Singular values of the normalized system. One of the nine is small when the pairs
// determine E. Three are small when the points lie in a plane or the camera only turned.
core::Vector constraint_singular_values(const std::vector<core::Point>& p,
                                        const std::vector<core::Point>& q);
// The same singular vectors with other singular values.
Mat3 with_singular_values(const Mat3& m, const core::Vec3& s);
// F with q^T F p = 0 and rank 2 from at least eight pairs of pixels; unit norm.
Mat3 fundamental_matrix(const std::vector<core::Point>& p, const std::vector<core::Point>& q);
// The fundamental matrix of normalized image points, moved to the nearest matrix with
// singular values (1, 1, 0), which are those of [t]_x R for a unit t.
Mat3 essential_matrix(const std::vector<core::Point>& p, const std::vector<core::Point>& q);

// --- poses from E ---

// The four (R, t) with [t]_x R = +-E and |t| = 1: two rotations, two directions.
std::vector<core::Pose3> decompose(const Mat3& e);
// For every pose, the number of pairs with positive depth in both cameras.
std::vector<int> points_in_front(const std::vector<core::Pose3>& poses,
                                 const std::vector<core::Point>& p,
                                 const std::vector<core::Point>& q);
// Minimizes the sum of squared Sampson distances over R and the direction of t.
core::Pose3 refine_pose(const core::Pose3& start, const std::vector<core::Point>& p,
                        const std::vector<core::Point>& q);

// --- the whole estimate ---

struct RelativePose {
  core::Pose3 linear;   // from the eight-point algorithm on the consensus set of RANSAC
  core::Pose3 refined;  // after minimizing the Sampson distance of `inliers`
  std::vector<int> inliers;
  std::vector<int> in_front;  // support of the four candidates in the consensus set
  std::vector<core::Trial> trials;
};

// RANSAC over eight-point samples, a linear fit to the consensus set, the choice among the
// four poses, and refinement. A model from eight noisy pairs misses many good ones, so the
// inliers are determined again with the refined pose until the set is stable (Hartley &
// Zisserman, Alg. 4.6). Points are normalized image coordinates, and so is the threshold.
// nullopt when no sample is supported by eight pairs.
std::optional<RelativePose> estimate_relative_pose(const std::vector<core::Point>& p,
                                                   const std::vector<core::Point>& q,
                                                   double threshold, core::Rng& rng,
                                                   double confidence = 0.99,
                                                   int max_trials = 1000);

}  // namespace slam::visual_geometry
