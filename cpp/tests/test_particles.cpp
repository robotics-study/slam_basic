// Shared particle operations, the mirror of python/tests/test_particles.py.

#include <algorithm>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/particles.hpp"

using slam::core::Pose;

TEST(Particles, EffectiveSampleSizeIsBetweenOneAndTheParticleCount) {
  EXPECT_EQ(slam::core::effective_sample_size({0.25, 0.25, 0.25, 0.25}), 4.0);
  EXPECT_EQ(slam::core::effective_sample_size({1.0, 0.0, 0.0, 0.0}), 1.0);
  EXPECT_EQ(slam::core::effective_sample_size({0.5, 0.5, 0.0, 0.0}), 2.0);
}

TEST(Particles, SystematicGivesFloorOrCeilingOfTheExpectedChildren) {
  const std::vector<double> weights{0.42, 0.05, 0.13, 0.4};
  for (const double uniform : {0.0, 0.3, 0.999}) {
    const std::vector<int> ancestors = slam::core::systematic(weights, uniform);
    ASSERT_EQ(ancestors.size(), 4u);
    EXPECT_TRUE(std::is_sorted(ancestors.begin(), ancestors.end()));
    for (int i = 0; i < 4; ++i) {
      const double children = static_cast<double>(std::count(ancestors.begin(), ancestors.end(), i));
      EXPECT_GE(children, std::floor(4 * weights[static_cast<size_t>(i)]));
      EXPECT_LE(children, std::ceil(4 * weights[static_cast<size_t>(i)]));
    }
  }
}

TEST(Particles, PoseStatisticsAverageTheHeadingOnTheCircle) {
  const double pi = slam::core::kPi;
  const auto [mean, deviation] =
      slam::core::pose_statistics({Pose{0.0, 1.0, pi - 0.1}, Pose{2.0, 1.0, -pi + 0.1}}, {0.5, 0.5});
  EXPECT_EQ(mean.x, 1.0);
  EXPECT_NEAR(std::abs(mean.theta), pi, 1e-12);
  EXPECT_NEAR(deviation[0], 1.0, 1e-12);
  EXPECT_NEAR(deviation[2], 0.1, 1e-12);
}
