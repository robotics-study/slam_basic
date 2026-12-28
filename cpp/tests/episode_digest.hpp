#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "slam/core/types.hpp"

namespace slam::test {

// One 64-bit number per scenario that pins every bit of its input stream: FNV-1a over the
// IEEE-754 bytes of all values of all steps, then the 3D points. python/tests/episode_digest.py computes the
// same digest, so equal constants in the two suites mean bit-identical simulators.
class EpisodeDigest {
 public:
  explicit EpisodeDigest(const slam::core::Episode& episode) {
    for (const slam::core::Step& step : episode.steps) add(step);
    for (const auto& p : episode.points) add(p);
    for (const auto& d : episode.descriptors) add(d);
  }
  std::uint64_t value() const { return h_; }

 private:
  void add(double v) {
    std::uint64_t bits = std::bit_cast<std::uint64_t>(v);
    for (int byte = 0; byte < 8; ++byte) h_ = (h_ ^ ((bits >> (8 * byte)) & 0xFF)) * 0x100000001B3ULL;
  }
  void add(const slam::core::Twist& d) { add(d.dx), add(d.dy), add(d.dtheta); }

  template <class T, size_t N>
  void add(const std::array<T, N>& values) {
    for (T v : values) add(static_cast<double>(v));
  }
  void add(const slam::core::Pose3& p) { add(p.r), add(p.t); }

  void add(const slam::core::Step& step) {
    add(step.t), add(step.gt.x), add(step.gt.y), add(step.gt.theta);
    if (step.has_odom) add(step.odom);
    for (const auto& p : step.scan) add(p.x), add(p.y);
    for (const auto& o : step.obs) add(o.id), add(o.bearing), add(o.range);
    for (size_t k = 0; k < step.detections.size(); ++k) {
      add(step.detections[k].bearing), add(step.detections[k].range), add(step.detection_ids[k]);
    }
    for (size_t k = 0; k < step.loops.size(); ++k) {
      add(step.loops[k].i), add(step.loops[k].d), add(step.loop_inliers[k] ? 1.0 : 0.0);
    }
    if (step.gt3) add(*step.gt3);
    if (step.has_features) add(step.camera_gt);
    for (size_t k = 0; k < step.features.size(); ++k) {
      const slam::core::Feature& f = step.features[k];
      add(f.u), add(f.v), add(f.id.value_or(-1)), add(f.u_right.value_or(-1.0));
      if (f.descriptor) add(*f.descriptor);
      add(step.feature_ids[k]);
    }
    if (step.stamp) add(*step.stamp);
    for (const auto& s : step.imu) add(s.stamp), add(s.gyro), add(s.accel);
    if (step.imu_gt) {
      add(step.imu_gt->velocity), add(step.imu_gt->gyro_bias), add(step.imu_gt->accel_bias);
    }
    if (step.cloud) {
      for (int count : *step.cloud) add(count);
    }
  }

  std::uint64_t h_ = 0xCBF29CE484222325ULL;
};

}  // namespace slam::test
