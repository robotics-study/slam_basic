#include "slam/graph_based/graphslam.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"

namespace slam::graph_based {

using namespace slam::core;

GraphSlam::GraphSlam(ParamSet params) : Estimator(std::move(params)) {
  start_ = {params_.get_float("x0"), params_.get_float("y0"),
            params_.get_float("theta_deg") * (kPi / 180.0)};
  prior_ = pose_information(params_.get_float("prior_sigma_xy"),
                            params_.get_float("prior_sigma_theta"));
  motion_ = pose_information(params_.get_float("sigma_xy"), params_.get_float("sigma_theta"));
  const double sigma_range = params_.get_float("sigma_range");
  const double sigma_bearing = params_.get_float("sigma_bearing");
  sensor_ = diagonal({1.0 / (sigma_range * sigma_range), 1.0 / (sigma_bearing * sigma_bearing)});
  options_.max_iterations = params_.get_int("max_iterations");
  options_.step_tolerance = params_.get_float("step_tolerance");
}

int GraphSlam::slot_of(const LandmarkObs& obs, const Pose& pose) {
  const auto known = std::find(ids_.begin(), ids_.end(), obs.id);
  if (known != ids_.end()) return static_cast<int>(known - ids_.begin());
  ids_.push_back(obs.id);
  const Point local{obs.range * libm_cos(obs.bearing), obs.range * libm_sin(obs.bearing)};
  landmarks_.push_back(robot_to_world(local, pose));
  return static_cast<int>(ids_.size()) - 1;
}

void GraphSlam::update(const Step& step, TraceRecorder* recorder) {
  Pose pose = start_;
  if (step.has_odom) {
    pose = pose_compose(poses_.back(), step.odom);
    odometry_.push_back(between_residual(step.t - 1, step.t, step.odom, motion_));
  }
  poses_.push_back(pose);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, pose);
    if (step.has_odom) recorder->constraint_added(step.t - 1, step.t, step.odom);
  }
  for (const LandmarkObs& obs : step.obs) {
    observations_.push_back({step.t, slot_of(obs, pose), obs.range, obs.bearing});
  }
}

std::vector<Pose> GraphSlam::poses_of(const std::vector<Vector>& state) const {
  std::vector<Pose> out;
  for (size_t t = 0; t < poses_.size(); ++t) out.push_back(to_pose(state[t]));
  return out;
}

std::vector<LandmarkEstimate> GraphSlam::landmarks_of(const std::vector<Vector>& state) const {
  std::vector<LandmarkEstimate> out;
  for (size_t slot = 0; slot < ids_.size(); ++slot) {
    const Vector& value = state[poses_.size() + slot];
    LandmarkEstimate e;
    e.id = ids_[slot];
    e.x = value[0];
    e.y = value[1];
    out.push_back(e);
  }
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.id < b.id; });
  return out;
}

EstimateResult GraphSlam::finalize(TraceRecorder* recorder) {
  const int n = static_cast<int>(poses_.size());
  const int total = n + static_cast<int>(landmarks_.size());
  std::vector<Variable> variables;
  for (const Pose& pose : poses_) variables.push_back(pose_variable(pose));
  for (const Point& lm : landmarks_) variables.push_back(point_variable(lm.x, lm.y));
  std::vector<Residual> residuals{prior_residual(0, start_, prior_)};
  residuals.insert(residuals.end(), odometry_.begin(), odometry_.end());
  for (const Observation& o : observations_) {
    residuals.push_back(bearing_range_residual(o.t, n + o.slot, o.range, o.bearing, sensor_));
  }
  std::vector<int> landmarks_first;
  for (int v = n; v < total; ++v) landmarks_first.push_back(v);
  for (int v = 0; v < n; ++v) landmarks_first.push_back(v);
  options_.order = landmarks_first;

  const Result result = optimize(variables, residuals, options_);
  if (recorder != nullptr) {
    for (const Iteration& iteration : result.history) {
      if (!iteration.accepted) continue;
      recorder->landmarks_updated(n - 1, landmarks_of(iteration.state));
      recorder->trajectory_found(poses_of(iteration.state));
    }
  }

  const auto factor = factorize(build_system(variables, residuals, result.state), landmarks_first);
  // The prior and the odometry reach every pose, so only non-finite input can fail here.
  if (!factor) throw std::runtime_error("graphslam: the information matrix is singular");
  EstimateResult out;
  out.poses = poses_of(result.state);
  out.has_landmarks = true;
  out.landmarks = landmarks_of(result.state);
  for (LandmarkEstimate& e : out.landmarks) {
    const int slot = static_cast<int>(std::find(ids_.begin(), ids_.end(), e.id) - ids_.begin());
    const Matrix cov = factor->covariance(n + slot, n + slot);
    e.has_sigma = true;
    e.sx = std::sqrt(cov[0][0]);
    e.sy = std::sqrt(cov[1][1]);
  }
  if (recorder != nullptr) recorder->landmarks_updated(n - 1, out.landmarks);
  return out;
}

}  // namespace slam::graph_based
