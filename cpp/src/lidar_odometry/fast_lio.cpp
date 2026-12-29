#include "slam/lidar_odometry/fast_lio.hpp"

#include <utility>

#include "slam/core/alignment.hpp"
#include "slam/core/se3.hpp"

namespace slam::lidar_odometry {

using core::Cloud;
using core::Pose3;
using core::Vec3;

FastLio::FastLio(core::ParamSet params)
    : Estimator(std::move(params)),
      inertial_(params_.get_string("motion") == "imu"),
      compensated_(params_.get_string("compensation") == "backward"),
      assumed_cov_(core::diagonal({params_.get_float("sigma_turn"), params_.get_float("sigma_step"),
                                   0.0, 0.0, 0.0, 0.0})),
      window_(params_.get_int("window")),
      threshold_(params_.get_float("curvature")),
      voxel_(params_.get_float("voxel")) {}

void FastLio::begin() {
  const core::Episode& episode = *episode_;
  lidar_.emplace(*episode.lidar, *episode.tick);
  period_ = static_cast<double>(episode.lidar->every) * *episode.tick;
  motion_ = core::first_motion(*episode.start, period_);
  filter_.emplace(params_, *episode.start);
}

void FastLio::update(const core::Step& step, core::TraceRecorder* recorder) {
  if (!filter_) begin();
  if (inertial_) filter_->propagate(step.imu);
  if (step.cloud) add(lidar_->decode(*step.cloud));
  const Pose3 pose = filter_->pose();
  const core::Pose planar = core::planar_pose(pose);
  poses_.push_back(planar);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, planar);
    recorder->pose3_estimated(step.t, pose);
  }
}

void FastLio::add(const std::vector<core::LidarPoint>& returns) {
  const Pose3 previous = filter_->pose();
  if (!inertial_) assume_constant_velocity();
  const core::PoseAt pose_at =
      inertial_ ? filter_->end_sweep() : core::constant_velocity(motion_, period_);
  Cloud raw;
  std::vector<int> ring;
  for (const core::LidarPoint& p : returns) {
    raw.push_back(p.point);
    ring.push_back(p.ring);
  }
  const std::vector<int> found =
      core::extract(raw, ring, window_, threshold_, voxel_).plane_targets;
  Cloud features = core::moved(lidar_->mount(), core::selected(raw, found));
  if (compensated_) {
    std::vector<double> offset;
    for (int i : found) offset.push_back(returns[i].offset);
    features = core::deskew(features, offset, pose_at);
  }
  if (!map_.empty()) filter_->correct(features, core::KdTree(map_));
  if (!inertial_) {
    // Through the logarithm, because rounding errors in the rotation would otherwise be fed
    // back into the next prediction and grow exponentially.
    const auto [rho, phi] = core::se3_log(core::compose(core::inverse(previous), filter_->pose()));
    motion_ = core::se3_exp(rho, phi);
  }
  for (const Vec3& p : core::moved(filter_->pose(), features)) map_.push_back(p);
  map_ = core::selected(map_, core::voxel_filter(map_, voxel_));
}

void FastLio::assume_constant_velocity() {
  const Pose3 next = core::compose(filter_->pose(), motion_);
  filter_->belief.state.nav.r = next.r;
  filter_->belief.state.nav.p = next.t;
  filter_->belief.cov = assumed_cov_;
}

core::EstimateResult FastLio::finalize(core::TraceRecorder*) {
  core::EstimateResult out;
  out.poses = poses_;
  return out;
}

}  // namespace slam::lidar_odometry
