// core/kdtree against the exhaustive search — the C++ mirror of python/tests/test_kdtree.py.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/kdtree.hpp"
#include "slam/core/rng.hpp"

using namespace slam::core;

namespace {

std::vector<Vec3> random_points(Rng& rng, int count, double reach, bool lattice) {
  std::vector<Vec3> out;
  for (int i = 0; i < count; ++i) {
    Vec3 p;
    for (double& v : p) {
      v = reach * (2.0 * rng.uniform01() - 1.0);
      if (lattice) v = std::round(v * 4.0) / 4.0;
    }
    out.push_back(p);
  }
  return out;
}

std::vector<Neighbor> exhaustive(const std::vector<Vec3>& points, const Vec3& q, int k,
                                 double radius) {
  std::vector<Neighbor> all;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double x = points[i][0] - q[0], y = points[i][1] - q[1], z = points[i][2] - q[2];
    const double square = x * x + y * y + z * z;
    if (square <= radius * radius) all.push_back({static_cast<int>(i), square});
  }
  std::stable_sort(all.begin(), all.end(),
                   [](const Neighbor& a, const Neighbor& b) { return a.square < b.square; });
  all.resize(std::min(all.size(), static_cast<std::size_t>(k)));
  return all;
}

}  // namespace

TEST(KdTree, NeighborsEqualTheExhaustiveSearch) {
  // On the lattice most distances occur several times, so the order by index decides.
  const double inf = std::numeric_limits<double>::infinity();
  for (bool lattice : {false, true}) {
    Rng rng(3);
    const std::vector<Vec3> points = random_points(rng, 600, 1.0, lattice);
    const std::vector<Vec3> queries = random_points(rng, 80, 1.2, lattice);
    const KdTree tree(points);
    for (auto [k, radius] : {std::pair{1, inf}, {5, inf}, {7, 0.4}, {1, 0.05}}) {
      for (const Vec3& q : queries) {
        const std::vector<Neighbor> got = tree.nearest(q, k, radius);
        const std::vector<Neighbor> want = exhaustive(points, q, k, radius);
        ASSERT_EQ(got.size(), want.size());
        for (std::size_t i = 0; i < got.size(); ++i) {
          EXPECT_EQ(got[i].index, want[i].index);
          EXPECT_EQ(got[i].square, want[i].square);
        }
      }
    }
  }
}

TEST(KdTree, RadiusIsInclusiveAndAnEmptyTreeAnswersNothing) {
  const KdTree tree({{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}});
  const std::vector<Neighbor> got = tree.nearest({-1.0, 0.0, 0.0}, 2, 1.0);
  ASSERT_EQ(got.size(), 1U);
  EXPECT_EQ(got[0].index, 0);
  EXPECT_EQ(got[0].square, 1.0);
  EXPECT_TRUE(KdTree().nearest({0.0, 0.0, 0.0}).empty());
}

TEST(KdTree, VoxelFilterKeepsTheFirstPointOfEveryCube) {
  const std::vector<Vec3> points{
      {0.1, 0.1, 0.1}, {0.9, 0.9, 0.9}, {-0.1, 0.1, 0.1}, {1.0, 0.0, 0.0}, {-0.9, 0.5, 0.5}};
  EXPECT_EQ(voxel_filter(points, 1.0), (std::vector<int>{0, 2, 3}));
  EXPECT_TRUE(voxel_filter({}, 1.0).empty());
}
