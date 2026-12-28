// core/metrics tests - the C++ mirror of python/tests/test_metrics.py: alignment that undoes
// any similarity transformation, relative errors that do not depend on the frame, the bounds
// of the NEES and the same pinned doubles.

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/rng.hpp"

namespace {

using namespace slam::core;

using Trajectory = std::vector<Pose>;

Trajectory drive(int steps = 40) {
  Trajectory poses{{1.0, 2.0, 0.3}};
  for (int k = 0; k < steps; ++k) {
    poses.push_back(pose_compose(poses.back(), {0.5, 0.0, k % 8 < 4 ? 0.1 : -0.05}));
  }
  return poses;
}

Trajectory noisy(Trajectory poses) {
  Rng rng(4);
  for (Pose& p : poses) {
    p.x += rng.gaussian(0.0, 0.1);
    p.y += rng.gaussian(0.0, 0.1);
  }
  return poses;
}

Trajectory moved(Trajectory poses, const Similarity& t) {
  for (Pose& p : poses) p = transformed(t, p);
  return poses;
}

const Matrix kCovariance{{0.04, 0.01, 0.002}, {0.01, 0.09, -0.004}, {0.002, -0.004, 0.01}};

TEST(Metrics, AlignmentUndoesASimilarityTransformation) {
  const Trajectory truth = drive();
  const Trajectory other = moved(truth, {0.5, 2.0, 3.0, -4.0});
  const Similarity found = align(other, truth, true);
  EXPECT_NEAR(found.scale, 2.0, 1e-12);
  EXPECT_NEAR(found.theta, -2.0, 1e-12);
  EXPECT_LT(ate_rmse(moved(other, found), truth), 1e-12);
  EXPECT_LT(aligned_ate_rmse(noisy(truth), truth), ate_rmse(noisy(truth), truth));
}

TEST(Metrics, ARobotThatDoesNotMoveHasNoDefinedRotation) {
  const Similarity found =
      align(Trajectory(3, {1.0, 1.0, 0.0}), Trajectory(3, {4.0, 5.0, 1.0}), true);
  EXPECT_EQ(found.scale, 1.0);
  EXPECT_EQ(found.theta, 0.0);
  EXPECT_EQ(found.x, 3.0);
}

TEST(Metrics, RelativeErrorsDoNotDependOnTheFrame) {
  const Trajectory truth = drive();
  const Trajectory estimate = noisy(truth);
  const RelativeError before = relative_error(estimate, truth, 2.0);
  const RelativeError after = relative_error(moved(estimate, {1.0, 1.0, 7.0, -3.0}), truth, 2.0);
  EXPECT_NEAR(after.translation, before.translation, 1e-12);
  EXPECT_NEAR(after.rotation, before.rotation, 1e-12);
  EXPECT_EQ(before.pairs, 37);
  const RelativeError turn = relative_error({{0, 0, 0}, {1, 0, -3.1}}, {{0, 0, 0}, {1, 0, 3.1}}, 1.0);
  EXPECT_NEAR(turn.rotation, 2.0 * kPi - 6.2, 1e-12);
}

TEST(Metrics, InvalidInputsAreRejected) {
  const Trajectory truth = drive(3);
  EXPECT_THROW(align({}, {}), std::invalid_argument);
  EXPECT_THROW(relative_error({}, truth, 1.0), std::invalid_argument);
  EXPECT_THROW(relative_error(truth, truth, 10.0), std::invalid_argument);
  EXPECT_THROW(nees({1.0, 1.0}, {{1.0, 1.0}, {1.0, 1.0}}), std::invalid_argument);
}

TEST(Metrics, NeesBounds) {
  const Interval bounds = nees_bounds(3, 50);
  EXPECT_NEAR(bounds.low, 2.3597, 1e-4);
  EXPECT_NEAR(bounds.high, 3.7160, 1e-4);
}

TEST(Metrics, PinnedValues) {
  const Trajectory truth = drive();
  const Trajectory estimate = noisy(truth);
  const Similarity found = align(estimate, truth, true);
  EXPECT_EQ(found.scale, 0.9974499952028023);
  EXPECT_EQ(found.theta, -0.00021557882988816875);
  EXPECT_EQ(found.x, 0.0031077973923183677);
  EXPECT_EQ(aligned_ate_rmse(estimate, truth), 0.1400159634725542);
  const RelativeError relative = relative_error(estimate, truth, 2.0);
  EXPECT_EQ(relative.translation, 0.2164170341900588);
  EXPECT_EQ(relative.rotation, 0.0);
  EXPECT_EQ(nees({0.1, -0.2, 0.05}, kCovariance), 0.9441489361702129);
}

}  // namespace
