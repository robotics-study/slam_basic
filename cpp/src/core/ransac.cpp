#include "slam/core/ransac.hpp"

#include <cmath>

namespace slam::core {

int required_samples(double inlier_ratio, int sample_size, double confidence, int limit) {
  double good = 1.0;
  for (int k = 0; k < sample_size; ++k) good *= inlier_ratio;
  if (good >= 1.0) return 1;
  const double miss = std::log(1.0 - good);
  if (miss == 0.0) return limit;
  const double n = std::log(1.0 - confidence) / miss;
  return n >= limit ? limit : std::max(1, static_cast<int>(std::ceil(n)));
}

}  // namespace slam::core
