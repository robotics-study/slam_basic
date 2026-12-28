#include "slam/core/particles.hpp"

#include <cmath>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"

namespace slam::core {

double effective_sample_size(const std::vector<double>& weights) {
  double square = 0.0;
  for (const double w : weights) square += w * w;
  return 1.0 / square;
}

std::vector<int> systematic(const std::vector<double>& weights, double uniform) {
  const int m = static_cast<int>(weights.size());
  const double inv_m = 1.0 / static_cast<double>(m);
  double u = uniform * inv_m;
  double c = weights[0];
  int i = 0;
  std::vector<int> ancestors;
  ancestors.reserve(weights.size());
  for (int k = 0; k < m; ++k) {
    while (i < m - 1 && u > c) {
      i += 1;
      c += weights[static_cast<size_t>(i)];
    }
    ancestors.push_back(i);
    u += inv_m;
  }
  return ancestors;
}

std::pair<Pose, std::array<double, 3>> pose_statistics(const std::vector<Pose>& poses,
                                                       const std::vector<double>& weights) {
  double x = 0.0, y = 0.0, s_sin = 0.0, s_cos = 0.0;
  for (size_t i = 0; i < poses.size(); ++i) {
    x += weights[i] * poses[i].x;
    y += weights[i] * poses[i].y;
    s_sin += weights[i] * libm_sin(poses[i].theta);
    s_cos += weights[i] * libm_cos(poses[i].theta);
  }
  const double theta = std::atan2(s_sin, s_cos);
  double var_x = 0.0, var_y = 0.0, var_t = 0.0;
  for (size_t i = 0; i < poses.size(); ++i) {
    const double dx = poses[i].x - x;
    const double dy = poses[i].y - y;
    const double dt = wrap(poses[i].theta - theta);
    var_x += weights[i] * (dx * dx);
    var_y += weights[i] * (dy * dy);
    var_t += weights[i] * (dt * dt);
  }
  return {Pose{x, y, theta}, {std::sqrt(var_x), std::sqrt(var_y), std::sqrt(var_t)}};
}

}  // namespace slam::core
