// cartographer, the mirror of python/tests/test_cartographer.py: the submap, the exactness of
// branch and bound, and the complete system.

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/rng.hpp"
#include "slam/graph_based/cartographer.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::graph_based;

namespace {

const double kHit = log_odds(0.7);
const double kMiss = log_odds(0.4);

ParamSet config() {
  return ParamSet::from_yaml(slam::test::repo_path("configs/graph_based/cartographer.yaml"));
}

// End points on the walls x = 3, x = -2, y = 2 and y = -1.5, seen from `pose`.
std::vector<Point> room(const Pose& pose, int beams = 72) {
  std::vector<Point> out;
  for (int k = 0; k < beams; ++k) {
    const double angle = pose.theta + 2.0 * kPi * k / beams;
    const double dx = std::cos(angle), dy = std::sin(angle);
    double reach = 1e9;
    const auto wall = [&](double limit, double start, double d) {
      if ((limit - start) * d > 0.0) reach = std::min(reach, (limit - start) / d);
    };
    wall(3.0, pose.x, dx);
    wall(-2.0, pose.x, dx);
    wall(2.0, pose.y, dy);
    wall(-1.5, pose.y, dy);
    out.push_back(world_to_robot({pose.x + reach * dx, pose.y + reach * dy}, pose));
  }
  return out;
}

Submap room_submap(double resolution = 0.1) {
  Submap submap(0, resolution, 5.0);
  for (double x : {0.0, 0.3, 0.6}) {
    const Pose pose{x, 0.1, 0.05 * x};
    submap.insert(pose, room(pose), kHit, kMiss);
  }
  return submap;
}

// The episode points into the grid of the scenario, so the scenario outlives it.
const slam::maps::Scenario& loop() {
  static const slam::maps::Scenario scenario =
      slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/loop01_scan_ring.yaml"));
  return scenario;
}

Episode ring(double noise = 1.0) {
  const slam::maps::Scenario& sc = loop();
  SensorConfig sensor = sc.sensor;
  sensor.sigma_range *= noise;
  Episode ep = build_episode(sc.grid, sc.waypoints, sc.step_meters, sensor, nullptr,
                             sc.sigma_xy * noise, sc.sigma_theta * noise, sc.seed, nullptr);
  return ep;
}

struct Outcome {
  EstimateResult result;
  std::map<std::string, double> metrics;
  std::vector<Match> matches;
};

Outcome run(const Episode& episode, const ParamSet& params, TraceRecorder* recorder = nullptr) {
  Cartographer estimator(params);
  Outcome out;
  out.result = estimator.run(episode, recorder);
  out.metrics = evaluate(out.result, episode);
  out.matches = estimator.matches();
  return out;
}

}  // namespace

TEST(Submap, AScanUpdatesEveryCellOnce) {
  Submap submap(0, 0.1, 2.0);
  // Two beams in the same direction: the cells of the shorter one are passed twice, and its
  // end point lies on the longer one.
  submap.insert({}, {{1.05, 0.05}, {0.55, 0.05}}, kHit, kMiss);
  const Cell start = submap.world_to_cell(0.0, 0.05);
  EXPECT_NEAR(submap.at(start.row, start.col), 0.4, 1e-12);
  EXPECT_NEAR(submap.at(start.row, start.col + 5), 0.7, 1e-12);
  EXPECT_NEAR(submap.at(start.row, start.col + 10), 0.7, 1e-12);
  EXPECT_TRUE(submap.occupied(start.row, start.col + 10));
  EXPECT_EQ(submap.at(start.row + 1, start.col), kPMin);
  EXPECT_EQ(submap.at(-1, 0), kPMin);
  submap.insert({}, {{1.05, 0.05}}, kHit, kMiss);
  EXPECT_NEAR(submap.at(start.row, start.col + 10), 49.0 / 58.0, 1e-12);
  for (int k = 0; k < 50; ++k) submap.insert({}, {{1.05, 0.05}}, kHit, kMiss);
  EXPECT_NEAR(submap.at(start.row, start.col + 10), kPMax, 1e-12);
  EXPECT_NEAR(submap.at(start.row, start.col), kPMin, 1e-12);
  EXPECT_EQ(submap.scans(), 52);
}

TEST(Submap, InterpolationPassesThroughTheCellsAndHasTheRightSlope) {
  const Submap submap = room_submap();
  const Cell cell = submap.world_to_cell(2.95, 0.55);
  const Point center = submap.cell_to_world(cell.row, cell.col);
  EXPECT_NEAR(submap.smooth(center.x, center.y)[0], submap.at(cell.row, cell.col), 1e-9);
  const double h = 1e-6;
  for (const Point p : {Point{2.93, 0.42}, Point{-1.97, -0.71}, Point{1.234, 1.961}}) {
    const auto [m, mx, my] = submap.smooth(p.x, p.y);
    EXPECT_NEAR(mx, (submap.smooth(p.x + h, p.y)[0] - submap.smooth(p.x - h, p.y)[0]) / (2 * h),
                1e-5);
    EXPECT_NEAR(my, (submap.smooth(p.x, p.y + h)[0] - submap.smooth(p.x, p.y - h)[0]) / (2 * h),
                1e-5);
  }
}

TEST(Submap, ResidualJacobianMatchesFiniteDifferences) {
  const Submap submap = room_submap();
  const Residual residual = occupied_space_residual(submap, {2.4, 0.7}, {{1.0}});
  const Vector state{0.52, -0.03, 0.04};
  const Evaluation at = residual.evaluate({state});
  const double h = 1e-6;
  for (size_t k = 0; k < 3; ++k) {
    Vector up = state, down = state;
    up[k] += h;
    down[k] -= h;
    const double slope =
        (residual.evaluate({up}).e[0] - residual.evaluate({down}).e[0]) / (2.0 * h);
    EXPECT_NEAR(at.jacobians[0][0][k], slope, 1e-5);
  }
}

TEST(Submap, MatchingRecoversADisplacedScan) {
  const Pose truth{0.4, -0.1, 0.1};
  const Pose guess{0.47, -0.04, 0.06};
  const Matrix weak = pose_information(1.0, 1.0);
  const Pose found = match(room_submap(0.05), room(truth), guess, weak, 0.1);
  EXPECT_LT(std::hypot(found.x - truth.x, found.y - truth.y), 0.03);
  EXPECT_LT(std::abs(found.theta - truth.theta), 0.005);
  // Without a scan the prior is all there is.
  const Pose alone = match(room_submap(), {}, guess, weak, 0.1);
  EXPECT_EQ(alone.x, guess.x);
  EXPECT_EQ(alone.theta, guess.theta);
}

TEST(BranchAndBound, PyramidLevelIsTheMaximumOverItsBlock) {
  const Submap submap = room_submap();
  const ScorePyramid pyramid(submap, 3);
  EXPECT_EQ(pyramid.depth(), 3);
  Rng rng(7);
  for (int n = 0; n < 300; ++n) {
    const int r = static_cast<int>(rng.uniform01() * 130.0) - 15;
    const int c = static_cast<int>(rng.uniform01() * 130.0) - 15;
    for (int h = 0; h < 4; ++h) {
      double largest = 0.0;
      for (int i = 0; i < 1 << h; ++i) {
        for (int j = 0; j < 1 << h; ++j) largest = std::max(largest, submap.at(r + i, c + j));
      }
      EXPECT_EQ(pyramid.score(h, {{r, c}}, 0, 0), largest);
    }
  }
}

TEST(BranchAndBound, EqualsTheExhaustiveSearch) {
  const Submap submap = room_submap();
  const Window window{0.6, 0.2, submap.resolution()};
  Rng rng(3);
  for (int n = 0; n < 6; ++n) {
    const double x = 0.8 * rng.uniform01() - 0.2;
    const double y = 0.6 * rng.uniform01() - 0.3;
    const std::vector<Point> scan = room({x, y, 0.0}, 40);
    const Pose guess{x + 0.3, y - 0.25, 0.08};
    const auto full = search(submap, ScorePyramid(submap, 0), scan, guess, window, 0.2);
    ASSERT_TRUE(full.has_value());
    EXPECT_EQ(full->evaluations, full->candidates);
    for (int depth : {1, 2, 4}) {
      const auto fast = search(submap, ScorePyramid(submap, depth), scan, guess, window, 0.2);
      ASSERT_TRUE(fast.has_value());
      EXPECT_EQ(fast->score, full->score);
      EXPECT_LT(fast->evaluations, full->evaluations);
    }
    EXPECT_LT(std::hypot(full->pose.x - x, full->pose.y - y), 0.15);
  }
}

TEST(BranchAndBound, NoMatchBelowTheMinimumScore) {
  const Submap submap = room_submap();
  std::vector<Point> scan = room({});
  for (Point& p : scan) p = {0.3 * p.x, 0.3 * p.y};  // a room of another size
  EXPECT_FALSE(
      search(submap, ScorePyramid(submap, 3), scan, {}, Window{0.3, 0.1, 0.1}, 0.6).has_value());
}

TEST(BranchAndBound, AngleStepMovesTheFarthestPointByOneCell) {
  const Window window{1.0, 0.3, 0.05};
  const double step = window.angle_step({{1.0, 0.0}, {3.0, 4.0}});
  EXPECT_NEAR(2.0 * 5.0 * std::sin(0.5 * step), 0.05, 1e-9);
  EXPECT_EQ(window.cells(), 20);
}

TEST(Cartographer, LoopClosureLowersTheError) {
  const Episode episode = ring();
  ParamSet params = config();
  std::ostringstream trace;
  TraceRecorder recorder(trace);
  const Outcome closed = run(episode, params, &recorder);
  // The value of the Python run, which is the same double.
  EXPECT_DOUBLE_EQ(closed.metrics.at("ate_rmse"), 0.09005689101676981);
  EXPECT_GT(closed.metrics.at("map_iou"), 0.28);
  EXPECT_GT(closed.matches.size(), 10u);
  size_t loops = 0;
  for (size_t at = trace.str().find("\"loop\":true"); at != std::string::npos;
       at = trace.str().find("\"loop\":true", at + 1)) {
    ++loops;
  }
  EXPECT_EQ(loops, closed.matches.size());
  params.set("close_loops", false);
  const Outcome front_end = run(episode, params);
  EXPECT_GT(front_end.metrics.at("ate_rmse"), 0.15);
  // A submap moves as a rigid body: its first scans keep their relative poses.
  for (size_t j = 1; j < 10; ++j) {
    const Twist a = pose_minus(front_end.result.poses[0], front_end.result.poses[j]);
    const Twist b = pose_minus(closed.result.poses[0], closed.result.poses[j]);
    EXPECT_LT(std::hypot(a.dx - b.dx, a.dy - b.dy), 0.05);
  }
}

TEST(Cartographer, WithoutNoiseOnlyTheCellSizeLimitsTheAccuracy) {
  const Episode episode = ring(0.0);
  ParamSet params = config();
  params.set("close_loops", false);
  const double coarse = run(episode, params).metrics.at("rpe_rmse");
  params.set("resolution", 0.05);
  const Outcome fine = run(episode, params);
  EXPECT_LT(coarse, 0.2 * 0.15 + 0.005);
  EXPECT_LT(fine.metrics.at("rpe_rmse"), 0.5 * coarse);
  for (size_t t = 0; t < episode.steps.size(); ++t) {
    EXPECT_LT(std::abs(wrap(fine.result.poses[t].theta - episode.steps[t].gt.theta)), 0.02);
  }
}

TEST(Cartographer, TheDepthOfTheTreeDoesNotChangeTheResult) {
  const Episode episode = ring();
  ParamSet params = config();
  params.set("window_xy", 0.5);
  const Outcome deep = run(episode, params);
  params.set("branch_depth", 0);
  const Outcome flat = run(episode, params);
  long evaluated = 0, all = 0;
  for (const Match& m : deep.matches) evaluated += m.evaluations;
  for (const Match& m : flat.matches) all += m.evaluations;
  EXPECT_LT(static_cast<double>(evaluated), 0.4 * static_cast<double>(all));
  for (size_t t = 0; t < episode.steps.size(); ++t) {
    EXPECT_EQ(deep.result.poses[t].x, flat.result.poses[t].x);
    EXPECT_EQ(deep.result.poses[t].theta, flat.result.poses[t].theta);
  }
}

TEST(Cartographer, InvalidParametersAreRejected) {
  ParamSet params = config();
  EXPECT_THROW(params.set("submap_scans", 0), std::exception);
  EXPECT_THROW(params.set("p_hit", 0.4), std::exception);
  EXPECT_THROW(params.set("p_miss", 0.6), std::exception);
  EXPECT_THROW(params.set("resolution", 0.0), std::exception);
  EXPECT_THROW(params.set("min_score", 1.5), std::exception);
}
