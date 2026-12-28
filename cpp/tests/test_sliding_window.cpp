// graph_based/sliding_window tests - the C++ mirror of python/tests/test_sliding_window.py.

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/sim.hpp"
#include "slam/graph_based/sliding_window.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

namespace {

using namespace slam::graph_based;
using slam::core::diagonal;
using slam::core::Matrix;
using slam::core::Pose;
using slam::core::pose_information;
using slam::core::Residual;
using slam::core::Step;
using slam::core::Vector;

// 400 and not 1 / 0.05^2, which is 1 ulp smaller than the value the Python run used.
const Matrix kSensor = diagonal({400.0, 1.0 / (0.03 * 0.03)});

std::vector<Step> episode(long long seed) {
  const auto sc = slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/loop01_ring.yaml"));
  return slam::core::build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor, &sc.landmarks,
                                   sc.sigma_xy, sc.sigma_theta, seed)
      .steps;
}

std::vector<Frame> run(const std::vector<Step>& steps, size_t count, int window, Strategy strategy,
                       double heading_information, double offset = 0.0) {
  WindowSettings s;
  s.window = window;
  s.strategy = strategy;
  s.start = {steps[0].gt.x, steps[0].gt.y, steps[0].gt.theta + offset};
  s.prior = diagonal({1e4, 1e4, heading_information});
  s.motion = pose_information(0.05, 0.035);
  s.sensor = kSensor;
  SlidingWindow smoother(s);
  std::vector<Frame> frames;
  for (size_t t = 0; t < count; ++t) frames.push_back(smoother.update(steps[t]));
  return frames;
}

double heading_sigma(const Frame& f) { return std::sqrt(f.covariance[2][2]); }

}  // namespace

TEST(SlidingWindow, PriorIsTheSchurComplement) {
  const std::vector<Vector> state{{0.1, 0.0, 0.05}, {1.0, 0.1, 0.2}, {2.0, 1.5}};
  const std::vector<Residual> residuals{
      slam::core::prior_residual(0, {0.0, 0.0, 0.0}, diagonal({4.0, 4.0, 9.0})),
      slam::core::between_residual(0, 1, {1.0, 0.0, 0.1}, {{9, 1, 0}, {1, 9, 0}, {0, 0, 16}}),
      slam::core::bearing_range_residual(0, 2, 2.4, 0.6, kSensor)};
  const Prior prior = marginalize(residuals, state, 0);
  EXPECT_EQ(prior.keys, (std::vector<int>{1, 2}));
  const std::vector<slam::core::Variable> variables{
      slam::core::pose_variable({0.1, 0.0, 0.05}, false),
      slam::core::pose_variable({1.0, 0.1, 0.2}, false), slam::core::point_variable(2.0, 1.5)};
  // The marginal covariance is the same block of the inverse, computed here without a prior.
  const auto full =
      slam::core::factorize(slam::core::build_system(variables, residuals, state)).value();
  const std::vector<slam::core::Variable> rest{variables[1], variables[2]};
  Residual kept = prior_as_residual(prior);
  kept.keys = {0, 1};
  const auto reduced =
      slam::core::factorize(slam::core::build_system(rest, {kept}, {state[1], state[2]})).value();
  for (int i = 0; i < 2; ++i) {
    const Matrix expected = full.covariance(i + 1, i + 1), got = reduced.covariance(i, i);
    for (size_t r = 0; r < got.size(); ++r) {
      for (size_t c = 0; c < got.size(); ++c) EXPECT_NEAR(got[r][c], expected[r][c], 1e-9);
    }
  }
}

TEST(SlidingWindow, MovedLinearizationPointAddsInformationAboutARotation) {
  const Residual seen = slam::core::bearing_range_residual(0, 1, 4.0, 0.0, kSensor);
  const Vector first{4.0, 0.0}, now{4.0, 0.2};
  const auto information = [&](const Residual& residual) {
    const auto out = residual.evaluate({{0.0, 0.0, 0.0}, now});
    double sum = 0.0;
    for (int r = 0; r < 2; ++r) {
      const double jv = out.jacobians[0][r][2] - now[1] * out.jacobians[1][r][0] +
                        now[0] * out.jacobians[1][r][1];
      sum += jv * jv * kSensor[r][r];
    }
    return sum;
  };
  EXPECT_NEAR(information(seen), 0.0, 1e-9);
  EXPECT_NEAR(information(held(seen, {std::nullopt, first})), 16.0, 1e-9);
}

TEST(SlidingWindow, OnlyFixedLinearizationPointsKeepTheHeadingUnknown) {
  const auto steps = episode(0);
  for (const Frame& f : run(steps, 12, 5, Strategy::FirstEstimates, 1e-4)) {
    EXPECT_NEAR(heading_sigma(f), 100.0, 0.1);
  }
  const auto mixed = run(steps, 12, 5, Strategy::Marginalized, 1e-4);
  EXPECT_NEAR(heading_sigma(mixed[4]), 100.0, 0.1);
  EXPECT_LT(heading_sigma(mixed.back()), 0.1);
}

// The same doubles as the Python run that document/scripts/theory-golden.json stores.
TEST(SlidingWindow, MatchesThePythonRun) {
  const auto steps = episode(42);
  struct Case {
    Strategy strategy;
    Pose pose;
    double variance;
    int iterations;
    size_t landmarks;
  };
  for (const Case& c : {Case{Strategy::Fixed,
                             {3.921966657694986, 8.108407796589455, 0.1674544329300041},
                             0.0008360753200793897, 5, 2},
                        Case{Strategy::Marginalized,
                             {3.5029970864502973, 8.3381361238839, 0.232239101324898},
                             0.005014835249410327, 9, 3},
                        Case{Strategy::FirstEstimates,
                             {3.964025132685639, 8.192205408816791, 0.16445839357452663},
                             0.042348543774980076, 5, 3}}) {
    const Frame last = run(steps, 20, 4, c.strategy, 25.0, 0.2).back();
    EXPECT_EQ(last.poses.size(), 4u);
    EXPECT_EQ(last.poses.back().x, c.pose.x);
    EXPECT_EQ(last.poses.back().y, c.pose.y);
    EXPECT_EQ(last.poses.back().theta, c.pose.theta);
    EXPECT_EQ(last.covariance[2][2], c.variance);
    EXPECT_EQ(last.iterations, c.iterations);
    EXPECT_EQ(last.landmarks.size(), c.landmarks);
  }
}

TEST(SlidingWindow, IllPosedProblemsAreRejected) {
  WindowSettings s;
  s.window = 1;
  EXPECT_THROW(SlidingWindow{s}, std::invalid_argument);
  s.window = 3;
  s.prior = diagonal({0.0, 0.0, 0.0});
  SlidingWindow free(s);
  EXPECT_THROW(free.update(Step{}), std::invalid_argument);
  const Residual flat =
      slam::core::prior_residual(0, {0.0, 0.0, 0.0}, diagonal({0.0, 1.0, 1.0}));
  EXPECT_THROW(marginalize({flat}, {{0.0, 0.0, 0.0}}, 0), std::invalid_argument);
}
