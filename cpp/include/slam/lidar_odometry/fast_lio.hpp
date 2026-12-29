#pragma once

#include <optional>
#include <set>
#include <string>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/lidar_inertial.hpp"

// fast_lio: tightly coupled LiDAR-inertial odometry with an iterated error-state Kalman filter
// (Xu & Zhang, FAST-LIO, RA-L 6(2), 2021). Mirrors python/slam/lidar_odometry/fast_lio.py, where
// the four stages (forward propagation, backward propagation, iterated update, map update) are
// described. The filter is core/lidar_inertial, which FAST-LIO2 uses as well.

namespace slam::lidar_odometry {

// The start pose and velocity are given and odometry is not read.
class FastLio final : public core::Estimator {
 public:
  explicit FastLio(core::ParamSet params);

  std::string name() const override { return "fast_lio"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::LIDAR, core::Capability::IMU};
  }
  void update(const core::Step& step, core::TraceRecorder* recorder) override;
  core::EstimateResult finalize(core::TraceRecorder* recorder) override;

  // Results of the last step.
  const core::LidarInertialFilter& filter() const { return *filter_; }
  const core::Cloud& map() const { return map_; }

 private:
  void begin();
  // Repeat the previous motion instead of integrating the IMU.
  void assume_constant_velocity();
  void add(const std::vector<core::LidarPoint>& returns);

  bool inertial_, compensated_;
  core::Matrix assumed_cov_;
  int window_;
  double threshold_, voxel_;
  std::optional<core::Lidar> lidar_;
  std::optional<core::LidarInertialFilter> filter_;
  double period_ = 0.0;
  core::Pose3 motion_;
  core::Cloud map_;
  std::vector<core::Pose> poses_;
};

}  // namespace slam::lidar_odometry
