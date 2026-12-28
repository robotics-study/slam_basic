#include "slam/core/metrics.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/stats.hpp"

namespace slam::core {

double ate_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts) {
  // Absolute trajectory error (position only) over the common index range.
  if (poses.size() != gts.size()) {
    throw std::runtime_error("ATE needs one estimate per ground-truth step");
  }
  double total = 0.0;
  for (size_t i = 0; i < poses.size(); ++i) {
    double dx = poses[i].x - gts[i].x;
    double dy = poses[i].y - gts[i].y;
    total += dx * dx + dy * dy;
  }
  return std::sqrt(total / static_cast<double>(poses.size()));
}

double rpe_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts) {
  // Relative pose error over consecutive steps (fixed twist-norm convention).
  if (poses.size() != gts.size()) {
    throw std::runtime_error("RPE needs one estimate per ground-truth step");
  }
  if (poses.size() < 2) return 0.0;
  double total = 0.0;
  for (size_t t = 1; t < poses.size(); ++t) {
    Twist e_hat = pose_minus(poses[t - 1], poses[t]);
    Twist e_gt = pose_minus(gts[t - 1], gts[t]);
    double dx = e_hat.dx - e_gt.dx;
    double dy = e_hat.dy - e_gt.dy;
    double dt = wrap(e_hat.dtheta - e_gt.dtheta);
    total += dx * dx + dy * dy + dt * dt;
  }
  return std::sqrt(total / static_cast<double>(poses.size() - 1));
}

double map_iou(const LogOddsGrid& est, const ScanGrid& gt) {
  // Occupied-cell IoU over the shared raster. The estimate must cover exactly the
  // ground-truth raster (same shape/resolution/origin) — a mapping estimator builds
  // its grid ON the scenario raster by construction.
  if (est.resolution != gt.resolution() || est.origin[0] != gt.origin()[0] ||
      est.origin[1] != gt.origin()[1] || est.height != gt.height() || est.width != gt.width()) {
    throw std::runtime_error("map_iou: estimate grid must share the ground-truth raster");
  }
  long long inter = 0, union_ = 0;
  for (int r = 0; r < gt.height(); ++r) {
    for (int c = 0; c < gt.width(); ++c) {
      bool est_occ = est.at(r, c) > 0.0;
      bool gt_occ = gt.occupied(r, c);
      if (est_occ && gt_occ) ++inter;
      if (est_occ || gt_occ) ++union_;
    }
  }
  if (union_ == 0) return 1.0;
  return static_cast<double>(inter) / static_cast<double>(union_);
}

std::optional<double> landmark_rmse(const std::vector<LandmarkEstimate>& estimated,
                                    const std::vector<Point>& gts) {
  // Position RMSE over ids present on both sides; absent when nothing matches.
  std::map<int, Point> gt_by_id;
  for (size_t id = 0; id < gts.size(); ++id) gt_by_id[static_cast<int>(id)] = gts[id];
  double total = 0.0;
  int n = 0;
  for (const LandmarkEstimate& e : estimated) {
    auto it = gt_by_id.find(e.id);
    if (it != gt_by_id.end()) {
      double dx = e.x - it->second.x;
      double dy = e.y - it->second.y;
      total += dx * dx + dy * dy;
      ++n;
    }
  }
  if (n == 0) return std::nullopt;
  return std::sqrt(total / static_cast<double>(n));
}

std::map<std::string, double> evaluate(const EstimateResult& result, const Episode& episode) {
  // The run's metric bundle (keys are sorted only at trace emission — a std::map
  // here is already sorted).
  std::vector<Pose> gts;
  for (const Step& s : episode.steps) gts.push_back(s.gt);
  std::map<std::string, double> metrics;
  metrics["ate_rmse"] = ate_rmse(result.poses, gts);
  metrics["rpe_rmse"] = rpe_rmse(result.poses, gts);
  if (result.has_grid) {
    metrics["map_iou"] = map_iou(result.grid, *episode.grid);
  }
  if (result.has_landmarks && episode.has_landmarks) {
    std::optional<double> lm = landmark_rmse(result.landmarks, episode.landmarks);
    if (lm.has_value()) metrics["landmark_rmse"] = *lm;
  }
  return metrics;
}

Similarity align(const std::vector<Pose>& poses, const std::vector<Pose>& gts, bool with_scale) {
  if (poses.size() != gts.size() || poses.empty()) {
    throw std::invalid_argument("alignment needs one estimate per ground-truth step");
  }
  const double n = static_cast<double>(poses.size());
  double mean[4] = {0.0, 0.0, 0.0, 0.0};
  for (size_t i = 0; i < poses.size(); ++i) {
    const double values[4] = {poses[i].x, poses[i].y, gts[i].x, gts[i].y};
    for (int k = 0; k < 4; ++k) mean[k] += values[k] / n;
  }
  double along = 0.0;
  double across = 0.0;
  double spread = 0.0;
  for (size_t i = 0; i < poses.size(); ++i) {
    const double px = poses[i].x - mean[0];
    const double py = poses[i].y - mean[1];
    const double qx = gts[i].x - mean[2];
    const double qy = gts[i].y - mean[3];
    along += px * qx + py * qy;
    across += px * qy - py * qx;
    spread += px * px + py * py;
  }
  const double length = std::sqrt(along * along + across * across);
  const double theta = length > 0.0 ? std::atan2(across, along) : 0.0;
  const double scale = with_scale && length > 0.0 ? length / spread : 1.0;
  const double c = scale * libm_cos(theta);
  const double s = scale * libm_sin(theta);
  return {scale, theta, mean[2] - (c * mean[0] - s * mean[1]), mean[3] - (s * mean[0] + c * mean[1])};
}

Pose transformed(const Similarity& t, const Pose& p) {
  const double c = t.scale * libm_cos(t.theta);
  const double s = t.scale * libm_sin(t.theta);
  return {c * p.x - s * p.y + t.x, s * p.x + c * p.y + t.y, wrap(p.theta + t.theta)};
}

double aligned_ate_rmse(const std::vector<Pose>& poses, const std::vector<Pose>& gts,
                        bool with_scale) {
  const Similarity t = align(poses, gts, with_scale);
  std::vector<Pose> moved;
  for (const Pose& p : poses) moved.push_back(transformed(t, p));
  return ate_rmse(moved, gts);
}

RelativeError relative_error(const std::vector<Pose>& poses, const std::vector<Pose>& gts,
                             double distance) {
  if (poses.size() != gts.size()) {
    throw std::invalid_argument("relative errors need one estimate per ground-truth step");
  }
  std::vector<double> traveled{0.0};
  for (size_t i = 1; i < gts.size(); ++i) {
    const double dx = gts[i].x - gts[i - 1].x;
    const double dy = gts[i].y - gts[i - 1].y;
    traveled.push_back(traveled.back() + std::sqrt(dx * dx + dy * dy));
  }
  double square = 0.0;
  double angle = 0.0;
  int pairs = 0;
  size_t end = 0;
  for (size_t start = 0; start < gts.size(); ++start) {
    // Equal steps add up to the distance only within rounding.
    while (end < gts.size() && traveled[end] - traveled[start] < distance - 1e-9) ++end;
    if (end == gts.size()) break;
    const Twist moved = pose_minus(poses[start], poses[end]);
    const Twist truth = pose_minus(gts[start], gts[end]);
    const double dx = moved.dx - truth.dx;
    const double dy = moved.dy - truth.dy;
    const double turn = wrap(moved.dtheta - truth.dtheta);
    square += dx * dx + dy * dy;
    angle += turn * turn;
    ++pairs;
  }
  if (pairs == 0) {
    throw std::invalid_argument("the trajectory is shorter than " + std::to_string(distance) + " m");
  }
  return {std::sqrt(square / pairs), std::sqrt(angle / pairs), pairs};
}

double nees(const Vector& error, const Matrix& covariance) {
  const auto low = cholesky(covariance);
  if (!low) throw std::invalid_argument("NEES needs a positive definite covariance");
  double total = 0.0;
  for (double w : solve_lower(*low, error)) total += w * w;
  return total;
}

Interval nees_bounds(int dof, int runs, double confidence) {
  const double tail = 0.5 * (1.0 - confidence);
  const int total = dof * runs;
  return {chi2_quantile(tail, total) / runs, chi2_quantile(1.0 - tail, total) / runs};
}

}  // namespace slam::core
