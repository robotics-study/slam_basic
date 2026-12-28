#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Benchmark metrics — the language-neutral scoring contract (core, not demos).
// Every demo reports these through run_finished; the definitions here ARE the spec
// (Python mirrors them operation for operation):
//
// - ate_rmse      sqrt(mean_t || p_hat(t) - p_gt(t)||^2) over ALL steps t = 0..T
//                 (position only, meters).
// - rpe_rmse      relative pose error: for every step t >= 1 the robot-frame twist
//                 difference e_t = pose_minus(est_{t-1}, est_t) - pose_minus(gt_{t-1},
//                 gt_t) (componentwise, dtheta wrapped), and sqrt(mean ||e_t||^2) with the
//                 FIXED norm
//                 sqrt(dx^2 + dy^2 + dtheta^2) — meters and radians share one norm by
//                 convention, so this number is a convention too: compare across
//                 algorithms/languages, not against other tools.
// - map_iou       occupied-cell IoU between the estimate's log-odds grid (occupied
//                 iff l > 0; unknown stays at its prior) and the ground-truth grid,
//                 over every cell of the (identically shaped — enforced here) raster.
//                 Both-empty is defined as 1.0.
// - landmark_rmse sqrt(mean over ids present in BOTH estimate and ground truth of
//                 ||(ex, ey) - (gx, gy)||^2); absent when either side has none.

double ate_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts);
double rpe_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts);
double map_iou(const LogOddsGrid& est, const ScanGrid& gt);
std::optional<double> landmark_rmse(const std::vector<LandmarkEstimate>& estimated,
                                    const std::vector<Point>& gts);

// The run's metric bundle. Returns a std::map — iteration is already key-sorted,
// the order Python sorts into at trace emission. ate/rpe always present; map_iou
// only when the result carries a grid, landmark_rmse only when both sides carry
// landmarks and at least one id matches.
std::map<std::string, double> evaluate(const EstimateResult& result, const Episode& episode);

// The functions below are not part of that bundle. They evaluate a trajectory whose reference
// frame is not fixed by the sensors (alignment), keep translation and rotation apart
// (relative errors over a distance), and test a covariance (NEES).

// x -> scale R(theta) x + (x, y).
struct Similarity {
  double scale = 1.0;
  double theta = 0.0;
  double x = 0.0;
  double y = 0.0;
};
// The transformation of the estimate that minimizes the summed squared distance of the
// positions: the planar case of Umeyama (TPAMI 1991). Without distinct positions every
// rotation is optimal, and the identity is returned.
Similarity align(const std::vector<Pose>& poses, const std::vector<Pose>& gts,
                 bool with_scale = false);
Pose transformed(const Similarity& t, const Pose& p);
// Absolute trajectory error after the best alignment of the whole trajectory.
double aligned_ate_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts,
                        bool with_scale = false);

// RMSE of the translation (m) and of the rotation (rad) over `pairs` sub-trajectories.
struct RelativeError {
  double translation = 0.0;
  double rotation = 0.0;
  int pairs = 0;
};
// Errors of the relative poses over sub-trajectories in which the ground truth travels
// `distance` meters (Zhang & Scaramuzza, IROS 2018). Every pose starts one. Throws if the
// trajectory is shorter.
RelativeError relative_error(const std::vector<Pose>& poses, const std::vector<Pose>& gts,
                             double distance);

// Normalized estimation error squared, e^T P^-1 e. Throws if P is not positive definite.
double nees(const Vector& error, const Matrix& covariance);
struct Interval {
  double low = 0.0;
  double high = 0.0;
};
// Two-sided interval that holds the mean NEES of `runs` independent runs of a consistent
// estimator with probability `confidence`.
Interval nees_bounds(int dof, int runs, double confidence = 0.95);

}  // namespace slam::core
