#pragma once

#include <optional>
#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/trajectory.hpp"
#include "slam/core/types.hpp"
#include "slam/core/world.hpp"

namespace slam::core {

// Spinning multi-ring LiDAR on a spline trajectory (spec/data_formats.md, "LiDAR 모델"). A
// scan is a range image: one integer per ray in firing order, 0 where nothing came back.

// One return: the point in the LiDAR frame at the time it was measured, `offset` seconds
// (<= 0) after the stamp of the step.
struct LidarPoint {
  Vec3 point{};
  int ring = 0;
  double offset = 0.0;
};

// What the data sheet says about the sensor. It turns range images into points; algorithms
// share it. `tick` is the time between steps.
class Lidar {
 public:
  Lidar(const LidarConfig& config, double tick);

  const LidarConfig& config() const { return config_; }
  const Pose3& mount() const { return mount_; }  // T_body_lidar
  const std::vector<Vec3>& directions() const { return directions_; }  // per ray
  const std::vector<double>& offsets() const { return offsets_; }      // per column

  // The returns of a range image, in firing order.
  std::vector<LidarPoint> decode(const std::vector<int>& cloud) const;

 private:
  LidarConfig config_;
  Pose3 mount_;
  std::vector<Vec3> directions_;
  std::vector<double> offsets_;
};

// Fires every column from the pose at its own time, so a scan taken while moving is
// distorted the way a real one is. `world` and `trajectory` must outlive the simulator. at(t)
// must be called once per scan in order, because every call advances the substream.
class LidarSimulator {
 public:
  LidarSimulator(const LidarConfig& config, const World& world, const Spline& trajectory,
                 long long seed);

  // The scan whose sweep ends at step t; empty when none does.
  std::optional<std::vector<int>> at(int t);

 private:
  Lidar lidar_;
  const World& world_;
  const Spline& trajectory_;
  Rng rng_;
};

}  // namespace slam::core
