// core/ikdtree and lidar_odometry/fast_lio2 — the C++ mirror of python/tests/test_ikdtree.py and
// python/tests/test_fast_lio2.py.

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/ikdtree.hpp"
#include "slam/core/metrics.hpp"
#include "slam/lidar_odometry/fast_lio2.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using slam::lidar_odometry::FastLio2;
using slam::lidar_odometry::MapRegion;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

Vec3 random_point(std::mt19937& rng, double low, double high) {
  std::uniform_real_distribution<double> at(low, high);
  const double x = at(rng);
  const double y = at(rng);
  return {x, y, at(rng)};
}

std::vector<Vec3> left_in(const IkdTree& tree) {
  std::vector<Vec3> out;
  for (int s : tree.slots()) out.push_back(tree.points()[s]);
  std::sort(out.begin(), out.end());
  return out;
}

std::vector<Vec3> sorted(std::vector<Vec3> points) {
  std::sort(points.begin(), points.end());
  return points;
}

bool inside(const Vec3& p, const Vec3& low, const Vec3& high) {
  return low[0] <= p[0] && p[0] < high[0] && low[1] <= p[1] && p[1] < high[1] && low[2] <= p[2] &&
         p[2] < high[2];
}

ParamSet params() {
  return ParamSet::from_yaml(slam::test::repo_path("configs/lidar_odometry/fast_lio2.yaml"));
}

Episode first(slam::maps::Scenario from, std::size_t steps) {
  Episode episode = demo::episode_of(from);
  episode.steps.resize(steps);
  return episode;
}

slam::maps::Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

}  // namespace

TEST(IkdTree, RandomOperationsAgreeWithAList) {
  std::mt19937 rng(0);
  std::vector<Vec3> expected;
  for (int i = 0; i < 200; ++i) expected.push_back(random_point(rng, 0.0, 10.0));
  IkdTree tree(expected);
  for (int round = 0; round < 60; ++round) {
    for (int i = 0; i < 25; ++i) {
      expected.push_back(random_point(rng, 0.0, 10.0));
      tree.insert(expected.back());
    }
    if (round % 3 == 0) {
      const Vec3 low = random_point(rng, -1.0, 9.0);
      const Vec3 edge = random_point(rng, 0.5, 7.0);
      const Vec3 high{low[0] + edge[0], low[1] + edge[1], low[2] + edge[2]};
      tree.delete_box(low, high);
      std::erase_if(expected, [&](const Vec3& p) { return inside(p, low, high); });
    }
    ASSERT_EQ(left_in(tree), sorted(expected));
    ASSERT_EQ(tree.size(), static_cast<int>(expected.size()));
    // Every slot in the plain tree stands for the same slot here, so the two must agree.
    const std::vector<int> slots = tree.slots();
    std::vector<Vec3> plain;
    for (int s : slots) plain.push_back(tree.points()[s]);
    const KdTree reference(plain);
    for (int i = 0; i < 20; ++i) {
      const Vec3 q = random_point(rng, -2.0, 12.0);
      for (const auto& [k, radius] : {std::pair{1, kInf}, std::pair{5, 1.5}}) {
        const std::vector<Neighbor> got = tree.nearest(q, k, radius);
        const std::vector<Neighbor> want = reference.nearest(q, k, radius);
        ASSERT_EQ(got.size(), want.size());
        for (std::size_t j = 0; j < got.size(); ++j) {
          ASSERT_EQ(got[j].index, slots[want[j].index]);
          ASSERT_EQ(got[j].square, want[j].square);
        }
      }
    }
  }
}

TEST(IkdTree, PointsAlongALineDoNotMakeAList) {
  const int n = 2000;
  IkdTree tree;
  for (int i = 0; i < n; ++i) tree.insert({static_cast<double>(i), 0.0, 0.0});
  EXPECT_LE(tree.height(), std::log(n) / std::log(1.0 / 0.6) + 10);
  EXPECT_LT(static_cast<double>(tree.rebuilt()) / n, 3.0 * std::log2(n));
}

TEST(IkdTree, ABoxThatCoversTheTreeOnlySetsLabels) {
  std::mt19937 rng(3);
  std::vector<Vec3> points;
  for (int i = 0; i < 500; ++i) points.push_back(random_point(rng, 0.0, 10.0));
  IkdTree tree(points);
  tree.delete_box({-1.0, -1.0, -1.0}, {11.0, 11.0, 11.0});
  EXPECT_EQ(tree.size(), 0);
  EXPECT_EQ(tree.rebuilt(), 0);
  EXPECT_TRUE(tree.slots().empty());
  EXPECT_TRUE(tree.nearest({0.0, 0.0, 0.0}, 2, kInf).empty());
  tree.insert({1.0, 2.0, 3.0});
  EXPECT_EQ(left_in(tree), (std::vector<Vec3>{{1.0, 2.0, 3.0}}));
  EXPECT_EQ(tree.nearest({0.0, 0.0, 0.0}, 1, kInf).at(0).square, 14.0);
}

TEST(IkdTree, DownsamplingKeepsThePointNearestToTheCenter) {
  std::mt19937 rng(5);
  IkdTree tree;
  std::map<Vec3, std::pair<double, Vec3>> best;
  for (int i = 0; i < 3000; ++i) {
    const Vec3 p = random_point(rng, 0.0, 4.0);
    Vec3 cell;
    double distance = 0.0;
    for (int k = 0; k < 3; ++k) {
      cell[k] = std::floor(p[k]);
      distance += (p[k] - cell[k] - 0.5) * (p[k] - cell[k] - 0.5);
    }
    const auto at = best.find(cell);
    const bool kept = tree.insert_downsampled(p, 1.0);
    EXPECT_EQ(kept, at == best.end() || distance < at->second.first);
    if (kept) best[cell] = {distance, p};
  }
  std::vector<Vec3> want;
  for (const auto& [cell, entry] : best) want.push_back(entry.second);
  EXPECT_EQ(left_in(tree), sorted(want));
}

TEST(IkdTree, TheEmptyTree) {
  IkdTree tree;
  tree.delete_box({0.0, 0.0, 0.0}, {1.0, 1.0, 1.0});
  EXPECT_EQ(tree.size(), 0);
  EXPECT_EQ(tree.height(), 0);
  EXPECT_TRUE(tree.nearest({0.0, 0.0, 0.0}, 3, kInf).empty());
}

TEST(FastLio2, TheRegionMovesWhenTheBallTouchesASide) {
  MapRegion region({0.0, 0.0, 0.0}, 40.0, 10.0, 1.5);  // ball 15 m, shift 5 m
  EXPECT_TRUE(region.follow({4.9, 0.0, 0.0}).empty());
  using Boxes = std::vector<std::pair<Vec3, Vec3>>;
  EXPECT_EQ(region.follow({5.0, 0.0, 0.0}),
            (Boxes{{{-20.0, -20.0, -20.0}, {-15.0, 20.0, 20.0}}}));
  EXPECT_EQ(region.low(), (Vec3{-15.0, -20.0, -20.0}));
  EXPECT_EQ(region.high(), (Vec3{25.0, 20.0, 20.0}));
  EXPECT_EQ(region.follow({0.0, 6.0, 0.0}),
            (Boxes{{{20.0, -20.0, -20.0}, {25.0, 20.0, 20.0}},
                   {{-20.0, -20.0, -20.0}, {20.0, -15.0, 20.0}}}));
  EXPECT_THROW(MapRegion({0.0, 0.0, 0.0}, 30.0, 10.0, 1.5), std::invalid_argument);
}

TEST(FastLio2, WhatTheEstimatorNeeds) {
  EXPECT_EQ(FastLio2(params()).required_capabilities(),
            (std::set<Capability>{Capability::LIDAR, Capability::IMU}));
  ParamSet bad = params();
  EXPECT_THROW(bad.set("stride", 0), std::runtime_error);
  EXPECT_THROW(bad.set("balance", 0.4), std::runtime_error);
  EXPECT_THROW(bad.set("resolution", 0.0), std::runtime_error);
}

TEST(FastLio2, TheFirstSteps) {
  // Pinned to the double, as in Python.
  struct Case {
    std::string name;
    std::size_t steps;
    double ate, rpe;
    int size, rebuilt;
  };
  for (const Case& c :
       {Case{"hall01_lidar_loop", 41, 0.002728858453872677, 0.0019858656313998823, 1839, 27948},
        Case{"corridor04_lidar_degenerate", 81, 0.009367184434088252, 0.004590567342459357, 1174,
             21309}}) {
    const Episode episode = first(scenario(c.name), c.steps);
    FastLio2 estimator(params());
    std::ostringstream trace;
    TraceRecorder recorder(trace);
    const auto metrics = evaluate(estimator.run(episode, &recorder), episode);
    EXPECT_EQ(metrics.at("ate_rmse"), c.ate) << c.name;
    EXPECT_EQ(metrics.at("rpe_rmse"), c.rpe) << c.name;
    EXPECT_EQ(estimator.tree().size(), c.size) << c.name;
    EXPECT_EQ(estimator.tree().rebuilt(), c.rebuilt) << c.name;
  }
}

TEST(FastLio2, WithoutNoise) {
  // What is left comes from planes fitted across edges and from the integration between IMU samples.
  slam::maps::Scenario clean = scenario("hall01_lidar_loop");
  clean.lidar->sigma_range = 0.0;
  clean.imu->sigma_gyro = clean.imu->sigma_accel = 0.0;
  clean.imu->sigma_gyro_walk = clean.imu->sigma_accel_walk = 0.0;
  const Episode episode = first(clean, 41);
  FastLio2 estimator(params());
  estimator.run(episode, nullptr);
  const Vec3& p = estimator.filter().belief.state.nav.p;
  const Vec3& t = episode.steps.back().gt3->t;
  EXPECT_LT(std::hypot(p[0] - t[0], p[1] - t[1], p[2] - t[2]), 0.01);
}
