// core/pose_gaussian tests - the C++ mirror of python/tests/test_pose_gaussian.py: an update
// that shrinks the covariance, does not depend on the order of the measurements and gives the
// same doubles as Python.

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/pose_gaussian.hpp"

namespace {

using namespace slam::core;

const PoseEstimate kPrior{{1.0, 2.0, 0.4},
                          {{0.04, 0.01, 0.002}, {0.01, 0.09, -0.004}, {0.002, -0.004, 0.01}}};
const Vector kR{0.05 * 0.05, 0.03 * 0.03};

std::vector<Innovation> seen(const PoseEstimate& e) {
  return {innovation(e.pose, {4.0, 3.0}, 3.2, -0.05), innovation(e.pose, {0.5, 5.0}, 3.0, 1.3),
          innovation(e.pose, {2.0, -1.0}, 3.1, -1.7)};
}

TEST(PoseGaussian, TheOrderOfTheMeasurementsDoesNotMatter) {
  std::vector<Innovation> list = seen(kPrior);
  const PoseEstimate a = correct(kPrior, list, kR);
  std::reverse(list.begin(), list.end());
  const PoseEstimate b = correct(kPrior, list, kR);
  EXPECT_NEAR(a.pose.x, b.pose.x, 1e-12);
  for (int i = 0; i < 3; ++i) {
    EXPECT_LT(a.covariance[i][i], kPrior.covariance[i][i]);
    for (int j = 0; j < 3; ++j) EXPECT_NEAR(a.covariance[i][j], b.covariance[i][j], 1e-14);
  }
}

TEST(PoseGaussian, NoMeasurementLeavesTheEstimate) {
  const PoseEstimate a = correct(kPrior, {}, kR);
  EXPECT_EQ(a.pose.x, kPrior.pose.x);
  EXPECT_EQ(a.covariance, kPrior.covariance);
  EXPECT_THROW(correct(kPrior, seen(kPrior), {-1.0, -1.0}), std::invalid_argument);
}

TEST(PoseGaussian, PinnedValues) {
  const PoseEstimate moved =
      propagate(kPrior, {0.7, -0.2, 0.5}, {{0.01, 0, 0}, {0, 0.01, 0}, {0, 0, 0.02}});
  const PoseEstimate after = correct(moved, seen(moved), kR);
  EXPECT_EQ(after.pose.x, 1.0251871387755198);
  EXPECT_EQ(after.pose.y, 1.9543369960849768);
  EXPECT_EQ(after.pose.theta, 0.4281792619318069);
  EXPECT_EQ(after.covariance[0][0], 0.001524656197649642);
  EXPECT_EQ(after.covariance[0][2], 5.5200305963703477e-05);
}

}  // namespace
