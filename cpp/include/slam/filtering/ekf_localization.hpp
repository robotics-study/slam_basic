#pragma once

#include <set>
#include <string>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/pose_gaussian.hpp"
#include "slam/core/types.hpp"

// ekf_localization - pose tracking on a known landmark map with the extended Kalman filter
// (Leonard & Durrant-Whyte, T-RA 1991; Thrun, Burgard & Fox 2005, Section 7.4). C++ mirror
// of python/slam/filtering/ekf_localization.py, the same operations in the same order.
//
// The map is the list of landmark positions and the association is given: an observation
// carries the id of its landmark. The state is the pose alone.
//
//   t = 0    the start pose with covariance diag(start_sigma_xy^2, start_sigma_xy^2,
//            start_sigma_theta^2).
//   t >= 1   prediction with the odometry command, noise diag(sigma_xy^2, sigma_xy^2,
//            sigma_theta^2) in the robot frame (core/pose_gaussian propagate).
//   every t  one correction with all observations of the step stacked into a single
//            measurement (core/pose_gaussian correct). The Jacobians of all rows are
//            evaluated at the prediction, so the order of the observations does not matter.

namespace slam::filtering {

class EkfLocalization final : public core::Estimator {
 public:
  explicit EkfLocalization(core::ParamSet params);

  std::string name() const override { return "ekf_localization"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::LANDMARKS};
  }
  void update(const core::Step& step, core::TraceRecorder* recorder) override;
  core::EstimateResult finalize(core::TraceRecorder* recorder) override;

  // The pose and its covariance after the last step.
  const core::PoseEstimate& estimate() const { return estimate_; }

 private:
  core::PoseEstimate estimate_;
  core::Matrix q_;  // covariance of the odometry command, robot frame
  core::Vector r_;  // variances of range and bearing
  std::vector<core::Pose> poses_;
};

}  // namespace slam::filtering
