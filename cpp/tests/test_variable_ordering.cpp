// graph_based/variable_ordering tests - the C++ mirror of
// python/tests/test_variable_ordering.py with the same pinned values.

#include <algorithm>
#include <numeric>
#include <set>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/rng.hpp"
#include "slam/graph_based/variable_ordering.hpp"

namespace {

using namespace slam::graph_based;
using slam::core::Point;
using slam::core::Rng;

std::vector<int> natural(int count) {
  std::vector<int> order(count);
  std::iota(order.begin(), order.end(), 0);
  return order;
}

// n lanes of n variables, each linked to the next one and to the neighboring lane.
struct Grid {
  std::vector<Pair> links;
  std::vector<Point> positions;
};
Grid grid_of(int n) {
  Grid g;
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c + 1 < n; ++c) g.links.push_back({n * r + c, n * r + c + 1});
  }
  for (int r = 0; r + 1 < n; ++r) {
    for (int c = 0; c < n; ++c) g.links.push_back({n * r + c, n * r + c + n});
  }
  for (int r = 0; r < n; ++r) {
    for (int c = 0; c < n; ++c) g.positions.push_back({double(c), double(r)});
  }
  return g;
}

Cost spent(const Grid& g, const std::vector<int>& order) {
  const int count = static_cast<int>(g.positions.size());
  return cost(eliminate(count, g.links, order), order, std::vector<int>(count, 1));
}

// Four poses on a line, driven around a loop: prior, three odometry steps, the way back.
const std::vector<Row> kRows{{{{0, 2.0}}, 0.0},
                             {{{0, -1.0}, {1, 1.0}}, 1.0},
                             {{{1, -1.0}, {2, 1.0}}, 1.1},
                             {{{2, -1.0}, {3, 1.0}}, -0.9},
                             {{{0, -1.0}, {3, 1.0}}, 0.9}};

}  // namespace

TEST(VariableOrdering, TreeHasAnOrderWithoutFillAndCycleHasNone) {
  const std::vector<Pair> tree{{0, 1}, {0, 2}, {0, 3}, {3, 4}, {3, 5}, {5, 6}};
  EXPECT_TRUE(eliminate(7, tree, minimum_degree(7, tree)).fill.empty());
  EXPECT_FALSE(eliminate(7, tree, natural(7)).fill.empty());
  std::vector<Pair> cycle;
  for (int k = 0; k < 9; ++k) cycle.push_back({k, (k + 1) % 9});
  Rng rng(1);
  for (int trial = 0; trial < 20; ++trial) {
    std::vector<int> order = natural(9);
    rng.shuffle(order);
    EXPECT_EQ(eliminate(9, cycle, order).fill.size(), 6u);
  }
}

TEST(VariableOrdering, CostOfADenseFactorAndOfAChain) {
  const int n = 7;
  std::vector<Pair> clique, chain;
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) clique.push_back({i, j});
  }
  EXPECT_EQ(cost(eliminate(n, clique, natural(n)), natural(n), std::vector<int>(n, 1)),
            (Cost{n * (n + 1) / 2, n * (n + 1) * (2 * n + 1) / 6}));
  for (int k = 0; k < 9; ++k) chain.push_back({k, k + 1});
  EXPECT_EQ(cost(eliminate(10, chain, natural(10)), natural(10), std::vector<int>(10, 3)),
            (Cost{9 * 15 + 6, 9 * 77 + 14}));
}

TEST(VariableOrdering, OrdersOfAGridArePinned) {
  const Grid small = grid_of(5);
  EXPECT_EQ(minimum_degree(25, small.links),
            (std::vector<int>{0, 4, 20, 24, 1, 3,  5,  9,  15, 19, 21, 23, 6,
                              8, 12, 16, 18, 2, 7, 10, 11, 13, 14, 17, 22}));
  EXPECT_EQ(nested_dissection(small.links, small.positions),
            (std::vector<int>{0, 5, 1, 6,  15, 20, 16, 21, 10, 11, 3,  8, 4,
                              9, 18, 23, 19, 24, 13, 14, 2, 7, 12, 17, 22}));
  const Grid large = grid_of(15);
  EXPECT_EQ(spent(large, natural(225)), (Cost{3389, 52907}));
  EXPECT_EQ(spent(large, minimum_degree(225, large.links)), (Cost{1833, 20051}));
  EXPECT_EQ(spent(large, nested_dissection(large.links, large.positions)), (Cost{2328, 29978}));
}

TEST(VariableOrdering, NestedDissectionPutsTheSeparatorLast) {
  const Grid g = grid_of(7);
  const std::vector<int> order = nested_dissection(g.links, g.positions);
  const std::set<int> last(order.end() - 7, order.end());
  for (int r = 0; r < 7; ++r) EXPECT_TRUE(last.contains(7 * r + 3));
  // Without distinct positions there is nothing to split.
  EXPECT_EQ(nested_dissection({{0, 1}, {1, 2}, {2, 3}}, std::vector<Point>(4, {1.0, 1.0})),
            natural(4));
}

TEST(VariableOrdering, BayesNetSolvesTheLoopInEveryOrder) {
  const std::vector<double> expected{0.0, 0.925, 1.95, 0.975};
  for (const std::vector<int>& order :
       {std::vector<int>{0, 1, 2, 3}, std::vector<int>{1, 2, 0, 3}, std::vector<int>{3, 1, 0, 2}}) {
    const std::map<int, double> x = back_substitute(bayes_net(kRows, order));
    for (int v = 0; v < 4; ++v) EXPECT_NEAR(x.at(v), expected[v], 1e-12);
  }
  const auto net = bayes_net(kRows, natural(4));
  // The same doubles as Python.
  EXPECT_EQ(net[1].r, 1.35400640077266);
  EXPECT_EQ(net[1].parents, (std::map<int, double>{{2, -0.7385489458759966},
                                                   {3, -0.12309149097933272}}));
  EXPECT_EQ(net[1].d, -0.307728727448332);
  EXPECT_THROW(eliminate_variable(kRows, 7), std::invalid_argument);
}
