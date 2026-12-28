// foundations/slam_problem tests - the C++ mirror of python/tests/test_slam_problem.py:
// closed forms, lever arms and the same pinned doubles.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/factors.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/foundations/slam_problem.hpp"

namespace {

using namespace slam::core;
using namespace slam::foundations;

const Pose kStart{1.0, 2.0, 0.4};

}  // namespace

TEST(SlamProblem, StraightLineClosedForm) {
  const int n = 40;
  const double d = 0.5, s = 0.02, q = 0.01;
  const auto path = dead_reckoning({}, std::vector<Twist>(n, Twist{d, 0.0, 0.0}), s, q);
  ASSERT_EQ(path.size(), 41u);
  EXPECT_EQ(path[0].covariance, zeros(3, 3));
  const Matrix& cov = path[n].covariance;
  EXPECT_NEAR(cov[0][0], n * s * s, 1e-12);
  EXPECT_NEAR(cov[1][1], n * s * s + d * d * q * q * (n - 1) * n * (2 * n - 1) / 6.0, 1e-12);
  EXPECT_NEAR(cov[2][2], n * q * q, 1e-12);
  EXPECT_NEAR(cov[1][2], d * q * q * n * (n - 1) / 2.0, 1e-12);
}

TEST(SlamProblem, PositionCovarianceIsASumOverLeverArms) {
  std::vector<Twist> square;
  for (int i = 0; i < 4; ++i) {
    square.push_back({1.0, 0.0, 0.0});
    square.push_back({1.0, 0.0, std::acos(-1.0) / 2.0});
  }
  const double s = 0.05, q = 0.03;
  const auto path = dead_reckoning(kStart, square, s, q);
  const Pose end = path.back().pose;
  double xx = 8 * s * s, xy = 0.0, yy = 8 * s * s;
  for (size_t k = 1; k < path.size(); ++k) {
    const double ax = -(end.y - path[k].pose.y), ay = end.x - path[k].pose.x;
    xx += q * q * ax * ax;
    xy += q * q * ax * ay;
    yy += q * q * ay * ay;
  }
  EXPECT_NEAR(path.back().covariance[0][0], xx, 1e-12);
  EXPECT_NEAR(path.back().covariance[0][1], xy, 1e-12);
  EXPECT_NEAR(path.back().covariance[1][1], yy, 1e-12);
}

TEST(SlamProblem, PositionUncertaintyIsSmallestNearTheCentroidOfThePath) {
  std::vector<Twist> out_and_back(10, Twist{1.0, 0.0, 0.0});
  out_and_back.insert(out_and_back.end(), 10, Twist{-1.0, 0.0, 0.0});
  const auto path = dead_reckoning({}, out_and_back, 0.001, 0.05);
  EXPECT_NEAR(path[10].covariance[1][1], 10e-6 + 0.0025 * 285.0, 1e-12);
  EXPECT_NEAR(path[15].covariance[1][1], 15e-6 + 0.0025 * 115.0, 1e-12);
  EXPECT_NEAR(path[20].covariance[1][1], 20e-6 + 0.0025 * 670.0, 1e-12);
}

// The full posterior of a chain of odometry edges: the marginals of H^-1 are P.
TEST(SlamProblem, PoseGraphWithoutLoopsHasTheCovarianceOfDeadReckoning) {
  const std::vector<Twist> odometry{{1.0, 0.0, 0.3}, {0.8, 0.1, -0.7}, {0.5, 0.0, 1.9}};
  const double s = 0.05, q = 0.035;
  const auto path = dead_reckoning(kStart, odometry, s, q);
  std::vector<Variable> variables;
  std::vector<Vector> state;
  std::vector<Residual> residuals;
  for (size_t k = 0; k < path.size(); ++k) {
    variables.push_back(pose_variable(path[k].pose, k == 0));
    state.push_back(variables.back().value);
    if (k > 0) {
      const int i = static_cast<int>(k);
      residuals.push_back(between_residual(i - 1, i, odometry[k - 1], pose_information(s, q)));
    }
  }
  const auto factor = factorize(build_system(variables, residuals, state));
  ASSERT_TRUE(factor);
  for (size_t k = 1; k < path.size(); ++k) {
    const int i = static_cast<int>(k);
    const Matrix cov = factor->covariance(i, i);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) EXPECT_NEAR(cov[r][c], path[k].covariance[r][c], 1e-12);
    }
  }
}

TEST(SlamProblem, PinnedDoublesSharedWithPython) {
  const auto path =
      dead_reckoning(kStart, std::vector<Twist>(5, Twist{0.5, 0.1, 0.3}), 0.05, 0.035);
  const PoseEstimate& end = path.back();
  EXPECT_EQ(end.pose.x, 1.8484285164581122);
  EXPECT_EQ(end.pose.y, 4.16556988075435);
  EXPECT_EQ(end.pose.theta, 1.9000000000000001);
  EXPECT_EQ(end.covariance, (Matrix{{0.021048410791484708, -0.0010149484977382273,
                                     -0.005954944069450488},
                                    {-0.0010149484977382273, 0.012761067179834176,
                                     0.0004213506757640344},
                                    {-0.005954944069450488, 0.0004213506757640344,
                                     0.006125000000000001}}));
}
