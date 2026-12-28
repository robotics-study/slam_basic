#include "slam/visual_slam/visual_odometry.hpp"

#include <algorithm>

namespace slam::visual_slam {

using namespace core;

VisualOdometry::VisualOdometry(ParamSet params)
    : VisualEstimator(std::move(params)), window_(params_.get_int("window")) {}

std::vector<int> VisualOdometry::latest() const {
  const int n = static_cast<int>(map_.keyframes.size());
  std::vector<int> out;
  for (int k = std::max(0, n - window_); k < n; ++k) out.push_back(k);
  return out;
}

std::optional<Located> VisualOdometry::track(const std::vector<Feature>& features, const Pose3&) {
  return map_.locate(features, map_.points_of(latest()), rng_);
}

void VisualOdometry::grow(int k, TraceRecorder*) {
  std::vector<int> others = latest();
  others.erase(std::remove(others.begin(), others.end(), k), others.end());
  map_.associate(k, map_.points_of(others));
  if (settings_.stereo) map_.add_stereo_points(k);
  for (const int other : others) map_.triangulate_pair(other, k);
  map_.adjust(latest());
}

}  // namespace slam::visual_slam
