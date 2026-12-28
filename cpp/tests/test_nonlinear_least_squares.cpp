// foundations/nonlinear_least_squares tests - the C++ mirror of
// python/tests/test_nonlinear_least_squares.py with the same pinned doubles.

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/foundations/nonlinear_least_squares.hpp"

namespace {

using namespace slam::core;
using namespace slam::foundations;

const std::vector<Point> kLandmarks{{3.0, 7.0}, {9.0, 7.0}, {3.0, 2.0}, {9.0, 2.0}};
const std::vector<double> kBearings{1.05, 0.302, -1.015, -0.312};
constexpr double kSigma = 0.03;

}  // namespace

TEST(NonlinearLeastSquares, ExactBearingsGiveBackThePosition) {
  const Point truth{4.0, 5.5};
  std::vector<double> z;
  for (const Point& l : kLandmarks) z.push_back(std::atan2(l.y - truth.y, l.x - truth.x));
  const Result result = localize_from_bearings(kLandmarks, z, kSigma, {6.0, 4.0});
  EXPECT_EQ(result.status, Status::Converged);
  EXPECT_NEAR(result.state[0][0], truth.x, 1e-9);
  EXPECT_NEAR(result.state[0][1], truth.y, 1e-9);
  EXPECT_EQ(bearing_cost(truth, kLandmarks, z, kSigma), 0.0);
}

TEST(NonlinearLeastSquares, GaussNewtonDivergesFromAFarStartAndLmConverges) {
  Options gauss_newton;
  gauss_newton.method = Method::GaussNewton;
  const Result lost = localize_from_bearings(kLandmarks, kBearings, kSigma, {11.0, 1.0},
                                             gauss_newton);
  EXPECT_NE(lost.status, Status::Converged);
  EXPECT_GT(std::abs(lost.state[0][0]), 1e6);
  for (int x = 1; x < 12; x += 2) {
    for (int y = 0; y < 10; y += 3) {
      const Point start{static_cast<double>(x), static_cast<double>(y)};
      const Result found = localize_from_bearings(kLandmarks, kBearings, kSigma, start);
      EXPECT_NEAR(found.state[0][0], 1.501, 1e-3);
      EXPECT_NEAR(found.state[0][1], 4.445, 1e-3);
    }
  }
  const Result on_landmark = localize_from_bearings(kLandmarks, kBearings, kSigma, kLandmarks[0]);
  EXPECT_NEAR(on_landmark.state[0][0], 1.501, 1e-3);
}

TEST(NonlinearLeastSquares, LandmarksAndBearingsMustPairUp) {
  EXPECT_THROW(localize_from_bearings(kLandmarks, {0.0}, kSigma, {0.0, 0.0}),
               std::invalid_argument);
  EXPECT_THROW(bearing_cost({0.0, 0.0}, kLandmarks, {0.0}, kSigma), std::invalid_argument);
}

TEST(NonlinearLeastSquares, PinnedDoublesSharedWithPython) {
  const Result result = localize_from_bearings(kLandmarks, kBearings, kSigma, {11.0, 1.0});
  EXPECT_EQ(result.state[0], (Vector{1.5005527828801273, 4.4454454581004015}));
  const Vector trials{20703.716875214435, 1399.0615173807073, 24229.973793126206,
                      24229.329281984414};
  for (size_t i = 0; i < trials.size(); ++i) EXPECT_EQ(result.history[i].trial_cost, trials[i]);
}
