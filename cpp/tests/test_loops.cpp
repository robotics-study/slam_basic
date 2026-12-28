// Simulated loop closure front end: correct, aliased and random constraints — the C++
// mirror of python/tests/test_loops.py.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/loops.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/types.hpp"

using slam::core::kPi;
using slam::core::LoopClosureConfig;
using slam::core::LoopClosureSimulator;
using slam::core::PlaceAlias;
using slam::core::Point;
using slam::core::Pose;
using slam::core::Step;
using slam::core::Twist;

namespace {

// Two laps of a 4 m square, 1 m per step: step k and step k + 16 share a pose.
std::vector<Pose> two_laps() {
  std::vector<Point> path;
  for (int lap = 0; lap < 2; ++lap) {
    path.insert(path.end(), {Point{1, 1}, Point{5, 1}, Point{5, 5}, Point{1, 5}});
  }
  path.push_back(Point{1, 1});
  return slam::core::resample(path, 1.0);
}

LoopClosureConfig exact() {
  LoopClosureConfig c;
  c.radius = 0.5;
  c.min_gap = 5;
  return c;
}

std::vector<Step> observe(const LoopClosureConfig& config, const std::vector<Pose>& poses) {
  LoopClosureSimulator simulator(config, poses, 42);
  std::vector<Step> steps(poses.size());
  for (size_t j = 0; j < poses.size(); ++j) {
    steps[j].t = static_cast<int>(j);
    simulator.observe(steps[j]);
  }
  return steps;
}

}  // namespace

TEST(Loops, NoiseFreeClosuresAreExactAndAppearOnlyOnTheSecondLap) {
  std::vector<Pose> poses = two_laps();
  ASSERT_EQ(poses.size(), 33u);
  std::vector<Step> steps = observe(exact(), poses);
  for (int j = 0; j < 33; ++j) {
    const Step& s = steps[static_cast<size_t>(j)];
    ASSERT_TRUE(s.has_loops);
    ASSERT_EQ(s.loops.size(), j < 16 ? 0u : 1u);
    if (j < 16) continue;
    EXPECT_TRUE(s.loop_inliers[0]);
    int i = s.loops[0].i;
    EXPECT_TRUE(j < 32 ? i == j - 16 : i == 0 || i == 16);
    Twist d = slam::core::pose_minus(poses[static_cast<size_t>(i)], poses[static_cast<size_t>(j)]);
    EXPECT_EQ(s.loops[0].d.dx, d.dx);
    EXPECT_EQ(s.loops[0].d.dy, d.dy);
    EXPECT_EQ(s.loops[0].d.dtheta, d.dtheta);
  }
}

TEST(Loops, MinGapExcludesTheRecentPast) {
  std::vector<Step> steps = observe(exact(), std::vector<Pose>(8));
  for (size_t j = 0; j < 8; ++j) {
    ASSERT_EQ(steps[j].loops.size(), j < 5 ? 0u : 1u);
    if (j >= 5) EXPECT_EQ(steps[j].loops[0].i, 0);  // equal distances: the smallest index
  }
}

TEST(Loops, AliasedClosuresAgreeOnOneWrongTransform) {
  std::vector<Pose> poses = two_laps();
  Pose north{5.0, 3.0, kPi / 2}, south{1.0, 3.0, -kPi / 2};
  LoopClosureConfig config = exact();
  config.aliases = {PlaceAlias{north, south, 0.1, 1.0}};
  std::vector<std::pair<int, int>> wrong;
  for (const Step& s : observe(config, poses)) {
    for (size_t k = 0; k < s.loops.size(); ++k) {
      if (s.loop_inliers[k]) continue;
      wrong.emplace_back(s.t, s.loops[k].i);
      const Pose& here = poses[static_cast<size_t>(s.t)];
      Pose claimed = slam::core::pose_compose(poses[static_cast<size_t>(s.loops[k].i)], s.loops[k].d);
      bool at_south = s.t != 22;
      Pose expected = slam::core::pose_compose(
          at_south ? north : south, slam::core::pose_minus(at_south ? south : north, here));
      EXPECT_NEAR(claimed.x, expected.x, 1e-12);
      EXPECT_NEAR(claimed.y, expected.y, 1e-12);
      EXPECT_GT(std::hypot(claimed.x - here.x, claimed.y - here.y), 3.9);
    }
  }
  EXPECT_EQ(wrong, (std::vector<std::pair<int, int>>{{14, 6}, {22, 14}, {30, 6}}));
}

TEST(Loops, RandomClosuresLinkPlacesThatAreApart) {
  std::vector<Pose> poses, laps = two_laps();
  for (int k = 0; k < 40; ++k) poses.insert(poses.end(), laps.begin(), laps.end());
  LoopClosureConfig config = exact();
  config.p_detect = 0.0;
  config.p_false = 0.25;
  config.sigma_theta = 0.1;
  int n = 0;
  double sum_sq = 0.0;
  for (const Step& s : observe(config, poses)) {
    for (size_t k = 0; k < s.loops.size(); ++k) {
      const Pose& a = poses[static_cast<size_t>(s.loops[k].i)];
      const Pose& b = poses[static_cast<size_t>(s.t)];
      EXPECT_FALSE(s.loop_inliers[k]);
      EXPECT_GE(s.t - s.loops[k].i, 5);
      EXPECT_GT(std::hypot(a.x - b.x, a.y - b.y), 0.5);
      EXPECT_LE(std::abs(s.loops[k].d.dx), 0.5);
      EXPECT_LE(std::abs(s.loops[k].d.dy), 0.5);
      sum_sq += s.loops[k].d.dtheta * s.loops[k].d.dtheta;
      ++n;
    }
  }
  EXPECT_NEAR(static_cast<double>(n) / static_cast<double>(poses.size()), 0.25, 0.04);
  EXPECT_NEAR(std::sqrt(sum_sq / n), 0.1, 0.012);
}
