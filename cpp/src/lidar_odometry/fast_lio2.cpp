#include "slam/lidar_odometry/fast_lio2.hpp"

#include <stdexcept>

#include "slam/core/alignment.hpp"
#include "slam/core/deskew.hpp"
#include "slam/core/se3.hpp"

namespace slam::lidar_odometry {

using core::Vec3;

MapRegion::MapRegion(const Vec3& center, double side, double reach, double relaxation)
    : ball_(relaxation * reach), shift_((relaxation - 1.0) * reach) {
  if (side <= 2.0 * relaxation * reach) {
    throw std::invalid_argument("map_side must exceed 2 * relaxation * range_max");
  }
  const double half = 0.5 * side;
  for (int k = 0; k < 3; ++k) {
    low_[k] = center[k] - half;
    high_[k] = center[k] + half;
  }
}

std::vector<std::pair<Vec3, Vec3>> MapRegion::follow(const Vec3& center) {
  std::vector<std::pair<Vec3, Vec3>> left;
  for (int k = 0; k < 3; ++k) {
    Vec3 low = low_;
    Vec3 high = high_;
    if (center[k] - low_[k] <= ball_) {
      low_[k] -= shift_;
      high_[k] -= shift_;
      low[k] = high_[k];
    } else if (high_[k] - center[k] <= ball_) {
      low_[k] += shift_;
      high_[k] += shift_;
      high[k] = low_[k];
    } else {
      continue;
    }
    left.emplace_back(low, high);
  }
  return left;
}

FastLio2::FastLio2(core::ParamSet params)
    : Estimator(std::move(params)),
      stride_(params_.get_int("stride")),
      resolution_(params_.get_float("resolution")),
      tree_({}, params_.get_float("balance"), params_.get_float("deletion")) {}

void FastLio2::begin() {
  const core::Episode& episode = *episode_;
  lidar_.emplace(*episode.lidar, *episode.tick);
  filter_.emplace(params_, *episode.start);
  region_.emplace(center(), params_.get_float("map_side"), episode.lidar->range_max,
                  params_.get_float("relaxation"));
}

Vec3 FastLio2::center() const { return core::act(filter_->pose(), lidar_->mount().t); }

void FastLio2::update(const core::Step& step, core::TraceRecorder* recorder) {
  if (!filter_) begin();
  filter_->propagate(step.imu);
  if (step.cloud) {
    for (const auto& [low, high] : region_->follow(center())) tree_.delete_box(low, high);
    add(lidar_->decode(*step.cloud));
  }
  const core::Pose3 pose = filter_->pose();
  const core::Pose planar = core::planar_pose(pose);
  poses_.push_back(planar);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, planar);
    recorder->pose3_estimated(step.t, pose);
  }
}

void FastLio2::add(const std::vector<core::LidarPoint>& returns) {
  core::Cloud points;
  std::vector<double> offset;
  for (std::size_t i = 0; i < returns.size(); i += static_cast<std::size_t>(stride_)) {
    points.push_back(returns[i].point);
    offset.push_back(returns[i].offset);
  }
  points = core::deskew(core::moved(lidar_->mount(), points), offset, filter_->end_sweep());
  if (tree_.size() > 0) filter_->correct(points, tree_);
  for (const Vec3& p : core::moved(filter_->pose(), points)) {
    tree_.insert_downsampled(p, resolution_);
  }
}

core::EstimateResult FastLio2::finalize(core::TraceRecorder*) {
  core::EstimateResult out;
  out.poses = poses_;
  return out;
}

}  // namespace slam::lidar_odometry
