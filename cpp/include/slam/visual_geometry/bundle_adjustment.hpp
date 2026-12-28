#pragma once

// Camera poses and points that together explain all images best, the page "Bundle
// Adjustment". C++ mirror of python/slam/visual_geometry/bundle_adjustment.py, same
// operation order.
//
// Minimizes the reprojection error of every observation over all poses and points (Triggs,
// McLauchlan, Hartley & Fitzgibbon, Bundle Adjustment - A Modern Synthesis, 2000). A point
// is seen by a few cameras and never interacts with another point, so the points are
// eliminated first and only a system between the cameras is left.

#include <optional>
#include <set>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_geometry {

struct Observation {
  int pose = 0;
  int point = 0;
  core::Vector pixel;  // (u, v), or (u, v, u_right) for a stereo pair
};

// Variables of the problem: poses are T_world_camera.
struct Bundle {
  std::vector<core::Pose3> poses;
  std::vector<core::Vec3> points;
};

struct BundleResult {
  Bundle bundle;
  core::Result result;  // variable i is pose i, variable poses.size() + j is point j
};

struct BundleOptions {
  std::set<int> fixed_poses{0};
  double sigma = 1.0;
  std::optional<double> huber;  // width in standard deviations
  int max_iterations = 50;
  double step_tolerance = 1e-6;
};

// rho'(chi2) of the Huber loss, which is quadratic up to |e| = width and linear beyond
// (Huber, Ann. Math. Stat. 35(1), 1964).
core::WeightFn huber_weights(double width);

// The first `count` blocks of a state are poses, the others points.
Bundle bundle_at(size_t count, const std::vector<core::Vector>& state);
// The free variables, points before the `count` poses: the elimination order that leaves
// the system between the cameras for the end.
std::vector<int> points_first(int count, const std::vector<int>& free);

// Levenberg-Marquardt over all poses that are not fixed and over all points. A point seen
// only by one camera has no depth without a stereo observation, and the damping then limits
// its motion along the ray. A point without observations stays where it is.
BundleResult bundle_adjust(const core::CameraConfig& camera, const Bundle& start,
                           const std::vector<Observation>& observations,
                           const BundleOptions& options = {});

core::System normal_equations(const core::CameraConfig& camera, const Bundle& at,
                              const std::vector<Observation>& observations,
                              const std::set<int>& fixed_poses = {0}, double sigma = 1.0);

// --- the system between the cameras ---

// S d = -rhs over the free poses, in the order of `poses`.
struct ReducedSystem {
  std::vector<int> poses;
  core::Matrix s;
  core::Vector rhs;
};
// The Schur complement of the point blocks, S = U - sum_j W_j V_j^-1 W_j^T. Two cameras are
// joined in S exactly when they share a point.
ReducedSystem reduced_system(const core::System& system, int count);

// --- gauge ---

// The seven changes that no image shows: three translations, three rotations and the scale
// of the world. Each lists one increment per variable. With stereo observations or a known
// distance the last one is visible.
std::vector<std::vector<core::Vector>> gauge_directions(const Bundle& bundle);

}  // namespace slam::visual_geometry
