// core/lidar_features — the C++ mirror of python/tests/test_lidar_features.py.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/kdtree.hpp"
#include "slam/core/lidar_features.hpp"

using namespace slam::core;

TEST(LidarFeatures, CurvatureOfARightAngle) {
  // With two neighbors on either side the differences sum to (3, 3, 0).
  const Cloud points{{1, 4, 0}, {2, 4, 0}, {3, 4, 0}, {3, 3, 0}, {3, 2, 0}};
  const std::vector<double> got = curvature(points, {0, 0, 0, 0, 0}, 2);
  EXPECT_EQ(got, (std::vector<double>{-1, -1, std::sqrt(18.0) / 20.0, -1, -1}));
}

TEST(LidarFeatures, CurvatureGrowsWithTheAngleOfIncidence) {
  // Rays 2 degrees apart. A wall hit at the angle a from its normal has the curvature
  // (w + 1)(2 w + 1) / 6 D^2 tan(a) / cos(a) to second order in the angle D between the rays.
  const double step = std::acos(-1.0) / 90.0;
  for (double a : {0.0, 15 * step, 22.5 * step}) {
    Cloud wall;
    for (int k = -5; k <= 5; ++k) wall.push_back({3.0, 3.0 * std::tan(a + k * step), 0.0});
    EXPECT_NEAR(curvature(wall, std::vector<int>(11, 0), 5)[5],
                11.0 * step * step * std::tan(a) / std::cos(a), 0.001);
  }
  // A right corner seen symmetrically has about (w + 1) D / 2 at any distance.
  for (double distance : {3.0, 8.0}) {
    Cloud corner;
    for (int k = -5; k <= 5; ++k) {
      const double t = std::tan(k * step), x = distance / (1.0 + std::abs(t));
      corner.push_back({x, x * t, 0.0});
    }
    EXPECT_NEAR(curvature(corner, std::vector<int>(11, 0), 5)[5], 3.0 * step, 0.015);
  }
}

TEST(LidarFeatures, TheFarSideOfAStepInRangeIsUnreliable) {
  Cloud points;
  for (double d : {5.0, 5.0, 5.0, 2.0, 2.0, 2.0, 5.0, 5.0, 5.0}) points.push_back({d, 0, 0});
  EXPECT_EQ(unreliable(points, std::vector<int>(9, 0), 2),
            (std::vector<bool>{false, true, true, false, false, false, true, true, false}));
}

TEST(LidarFeatures, LinesAndPlanesFittedToTheMap) {
  Cloud line, plane;
  for (int k = 0; k < 5; ++k) line.push_back({1.0, 1.0, 0.1 * k});
  for (int i = 0; i < 25; ++i) plane.push_back({0.1 * (i / 5), 0.1 * (i % 5), 0.0});
  const std::vector<Pair> got = map_pairs({{0.9, 1.0, 0.2}}, KdTree(line), true);
  ASSERT_EQ(got.size(), 1U);
  EXPECT_NEAR(got[0].projector[0], 1.0, 1e-12);
  EXPECT_NEAR(got[0].projector[5], 0.0, 1e-12);
  EXPECT_TRUE(map_pairs({{0.2, 0.2, 0.1}}, KdTree(plane), true).empty());
  EXPECT_EQ(map_pairs({{0.2, 0.2, 0.1}}, KdTree(plane), false).size(), 1U);
}

TEST(LidarFeatures, TheNeighborhoodDecidesWhichPlanesCount) {
  // Points on a floor and on a wall that meet at x = 0. Ten neighbors reach around the edge.
  Cloud points;
  for (int i = 1; i < 6; ++i) {
    for (int j = 0; j < 5; ++j) points.push_back({0.2 * i, 0.2 * j, 0.0});
  }
  for (int j = 0; j < 5; ++j) {
    for (int k = 0; k < 6; ++k) points.push_back({0.0, 0.2 * j, 0.2 * k});
  }
  const KdTree tree(points);
  const Cloud near_edge{{0.2, 0.4, 0.05}}, far{{0.9, 0.4, 0.05}};
  const std::vector<Pair> slanted = map_pairs(near_edge, tree, false, {10, 2.0, 0.1});
  ASSERT_EQ(slanted.size(), 1U);
  EXPECT_LT(slanted[0].projector[5], 0.99);
  EXPECT_TRUE(map_pairs(near_edge, tree, false, {10, 2.0, 1e-4}).empty());
  ASSERT_EQ(map_pairs(far, tree, false, {10, 2.0, 1e-4}).size(), 1U);
  EXPECT_TRUE(map_pairs(far, tree, false, {10, 0.2, 0.1}).empty());
}
