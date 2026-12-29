#pragma once

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/ikdtree.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/lidar_inertial.hpp"

// fast_lio2: LiDAR-inertial odometry that registers raw points to a map in an incremental k-d tree
// (Xu, Cai, He, Lin & Zhang, FAST-LIO2, T-RO 38(4), 2022). Mirrors
// python/slam/lidar_odometry/fast_lio2.py, where the differences from fast_lio are described.

namespace slam::lidar_odometry {

// The cube of the world that the map covers.
class MapRegion {
 public:
  MapRegion(const core::Vec3& center, double side, double reach, double relaxation);

  // Move the cube along every axis on which the ball around `center` touches a side. Returns the
  // boxes (low, high) that are no longer covered.
  std::vector<std::pair<core::Vec3, core::Vec3>> follow(const core::Vec3& center);

  const core::Vec3& low() const { return low_; }
  const core::Vec3& high() const { return high_; }

 private:
  double ball_, shift_;
  core::Vec3 low_{}, high_{};
};

// The start pose and velocity are given and odometry is not read.
class FastLio2 final : public core::Estimator {
 public:
  explicit FastLio2(core::ParamSet params);

  std::string name() const override { return "fast_lio2"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::LIDAR, core::Capability::IMU};
  }
  void update(const core::Step& step, core::TraceRecorder* recorder) override;
  core::EstimateResult finalize(core::TraceRecorder* recorder) override;

  // Results of the last step.
  const core::LidarInertialFilter& filter() const { return *filter_; }
  const core::IkdTree& tree() const { return tree_; }
  const MapRegion& region() const { return *region_; }

 private:
  void begin();
  core::Vec3 center() const;  // of the LiDAR, in the world
  void add(const std::vector<core::LidarPoint>& returns);

  int stride_;
  double resolution_;
  std::optional<core::Lidar> lidar_;
  std::optional<core::LidarInertialFilter> filter_;
  std::optional<MapRegion> region_;
  core::IkdTree tree_;
  std::vector<core::Pose> poses_;
};

}  // namespace slam::lidar_odometry
