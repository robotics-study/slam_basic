#pragma once

#include <optional>
#include <set>
#include <string>
#include <vector>

#include "slam/core/deskew.hpp"
#include "slam/core/error_state.hpp"
#include "slam/core/estimator.hpp"
#include "slam/core/kdtree.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/lidar_features.hpp"

// fast_lio: tightly coupled LiDAR-inertial odometry with an iterated error-state Kalman filter
// (Xu & Zhang, FAST-LIO, RA-L 6(2), 2021). Mirrors python/slam/lidar_odometry/fast_lio.py, where
// the four stages (forward propagation, backward propagation, iterated update, map update) are
// described.

namespace slam::lidar_odometry {

// H^T R^-1 H and H^T R^-1 r over (dtheta, dp), and the number of planes they come from.
struct Observation {
  core::Matrix lam;
  core::Vector b;
  int planes = 0;
};

// The distances of the features, seen from the pose of `nav`, to the planes of the map. `sigma`
// is their standard deviation; from `max_residual` on a feature is not used.
Observation observe(const core::NavState& nav, const core::Cloud& features,
                    const core::KdTree& tree, const core::Neighborhood& near, double sigma,
                    double max_residual);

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
  const core::Belief& belief() const { return belief_; }
  const core::Cloud& map() const { return map_; }
  int planes() const { return planes_; }

 private:
  void begin();
  core::Pose3 pose() const { return {belief_.state.nav.r, belief_.state.nav.p}; }
  void propagate(const std::vector<core::ImuSample>& samples);
  // The motion during the sweep that has just ended, for the correction of its points.
  core::PoseAt during_sweep() const;
  // Repeat the previous motion instead of integrating the IMU.
  void assume_constant_velocity();
  void add(const std::vector<core::LidarPoint>& returns);
  void correct(const core::Cloud& features);

  bool inertial_, compensated_;
  core::ImuNoise noise_;
  double gravity_;
  core::Matrix start_cov_, assumed_cov_;
  int window_;
  double threshold_;
  core::Neighborhood near_;
  double sigma_, max_residual_;
  int iterations_;
  double tolerance_, voxel_;
  std::optional<core::Lidar> lidar_;
  double period_ = 0.0;
  core::Pose3 motion_;
  std::vector<core::ImuSample> samples_;  // since the end of the previous sweep
  core::Belief belief_;
  core::Cloud map_;
  int planes_ = 0;
  std::vector<core::Pose> poses_;
};

}  // namespace slam::lidar_odometry
