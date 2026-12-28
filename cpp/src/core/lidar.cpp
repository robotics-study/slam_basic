#include "slam/core/lidar.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

Lidar::Lidar(const LidarConfig& config, double tick)
    : config_(config), mount_(from_degrees(config.mount)) {
  double low = config.elevation_deg[0], high = config.elevation_deg[1];
  double gaps = static_cast<double>(std::max(config.rings - 1, 1));
  double columns = static_cast<double>(config.columns);
  double period = static_cast<double>(config.every) * tick;
  for (int c = 0; c < config.columns; ++c) {
    double az = -kPi + 2.0 * kPi * (static_cast<double>(c) / columns);
    for (int i = 0; i < config.rings; ++i) {
      double el = (low + static_cast<double>(i) * (high - low) / gaps) * (kPi / 180.0);
      directions_.push_back(
          {libm_cos(el) * libm_cos(az), libm_cos(el) * libm_sin(az), libm_sin(el)});
    }
    offsets_.push_back(static_cast<double>(c + 1 - config.columns) / columns * period);
  }
}

std::vector<LidarPoint> Lidar::decode(const std::vector<int>& cloud) const {
  std::vector<LidarPoint> out;
  size_t rings = static_cast<size_t>(config_.rings);
  for (size_t k = 0; k < cloud.size(); ++k) {
    if (cloud[k] == 0) continue;
    double range = static_cast<double>(cloud[k]) * config_.resolution;
    const Vec3& d = directions_[k];
    out.push_back({{range * d[0], range * d[1], range * d[2]},
                   static_cast<int>(k % rings),
                   offsets_[k / rings]});
  }
  return out;
}

LidarSimulator::LidarSimulator(const LidarConfig& config, const World& world,
                               const Spline& trajectory, long long seed)
    : lidar_(config, trajectory.tick()),
      world_(world),
      trajectory_(trajectory),
      rng_(substream(seed, Stream::LIDAR)) {}

std::optional<std::vector<int>> LidarSimulator::at(int t) {
  const LidarConfig& config = lidar_.config();
  if (t == 0 || t % config.every != 0) return std::nullopt;
  double stamp = trajectory_.stamp(t);
  std::vector<int> counts;
  counts.reserve(lidar_.directions().size());
  auto direction = lidar_.directions().begin();
  for (double offset : lidar_.offsets()) {
    Pose3 pose = compose(trajectory_.pose(stamp + offset), lidar_.mount());
    for (int i = 0; i < config.rings; ++i, ++direction) {
      double range = world_.cast(pose.t, rotate(pose.r, *direction));
      double noise = rng_.gaussian(0.0, config.sigma_range);
      bool seen = config.range_min <= range && range <= config.range_max;
      double count = seen ? std::floor((range + noise) / config.resolution + 0.5) : 0.0;
      counts.push_back(static_cast<int>(std::max(count, 0.0)));
    }
  }
  return counts;
}

}  // namespace slam::core
