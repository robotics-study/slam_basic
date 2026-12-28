// core/alignment — the C++ mirror of python/tests/test_alignment.py.

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/alignment.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"

using namespace slam::core;

namespace {

Vec3 random_vector(Rng& rng) {
  return {rng.gaussian(0.0, 1.0), rng.gaussian(0.0, 1.0), rng.gaussian(0.0, 1.0)};
}

// A A^T + 0.1 I
Symmetric random_positive(Rng& rng) {
  Symmetric m{0.1, 0.0, 0.0, 0.1, 0.0, 0.1};
  for (int k = 0; k < 3; ++k) {
    const Symmetric o = outer(random_vector(rng));
    for (std::size_t i = 0; i < m.size(); ++i) m[i] += o[i];
  }
  return m;
}

double entry(const Symmetric& m, int r, int c) {
  constexpr int kIndex[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};
  return m[static_cast<std::size_t>(kIndex[r][c])];
}

double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

}  // namespace

TEST(Alignment, EigenvaluesAndEigenvectors) {
  Rng rng(11);
  std::vector<Symmetric> all{kUnit, {1, 0, 0, 3, 0, 2}, {}, {1, 1, 1, 1, 1, 1}};
  for (int i = 0; i < 200; ++i) all.push_back(random_positive(rng));
  for (const Symmetric& m : all) {
    const auto [values, axes] = symmetric_eigen(m);
    EXPECT_GE(values[0], values[1]);
    EXPECT_GE(values[1], values[2]);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        double rebuilt = 0.0;
        for (std::size_t k = 0; k < 3; ++k) rebuilt += values[k] * axes[k][r] * axes[k][c];
        EXPECT_NEAR(rebuilt, entry(m, r, c), 1e-13);
        EXPECT_NEAR(dot(axes[r], axes[c]), r == c ? 1.0 : 0.0, 1e-14);
      }
    }
  }
}

TEST(Alignment, ShapeOfAPlaneAndOfALine) {
  const Vec3 n{1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0}, u{2.0 / 3.0, 1.0 / 3.0, -2.0 / 3.0};
  const Vec3 v{-2.0 / 3.0, 2.0 / 3.0, -1.0 / 3.0};
  std::vector<Vec3> plane, line;
  std::vector<Neighbor> all;
  Rng rng(2);
  for (int i = 0; i < 20; ++i) {
    const double a = rng.gaussian(0.0, 1.0), b = rng.gaussian(0.0, 1.0);
    plane.push_back({a * u[0] + b * v[0], a * u[1] + b * v[1], a * u[2] + b * v[2]});
    line.push_back({a * u[0], a * u[1], a * u[2]});
    all.push_back({i, 0.0});
  }
  const Shape flat = shape(plane, all), straight = shape(line, all);
  EXPECT_NEAR(std::abs(dot(flat.axes[2], n)), 1.0, 1e-13);
  EXPECT_NEAR(flat.values[2], 0.0, 1e-14);
  EXPECT_NEAR(std::abs(dot(straight.axes[0], u)), 1.0, 1e-13);
  EXPECT_NEAR(straight.values[1], 0.0, 1e-14);
}

TEST(Alignment, NormalEquationsAreTheSumOverThePairs) {
  Rng rng(4);
  NormalEquations equations;
  std::array<std::array<double, 6>, 6> h{};
  std::array<double, 6> b{};
  for (int i = 0; i < 30; ++i) {
    const Vec3 y = random_vector(rng), e = random_vector(rng);
    const Symmetric m = random_positive(rng);
    const double w = 0.1 * i;
    equations.add(y, e, m, w);
    const double j[3][6] = {{1, 0, 0, 0, y[2], -y[1]}, {0, 1, 0, -y[2], 0, y[0]},
                            {0, 0, 1, y[1], -y[0], 0}};
    for (int r = 0; r < 6; ++r) {
      for (int p = 0; p < 3; ++p) {
        for (int q = 0; q < 3; ++q) {
          const double left = w * j[p][r] * entry(m, p, q);
          b[r] += left * e[q];
          for (int c = 0; c < 6; ++c) h[r][c] += left * j[q][c];
        }
      }
    }
  }
  const Matrix got = equations.h();
  for (int r = 0; r < 6; ++r) {
    EXPECT_NEAR(equations.b()[r], b[r], 1e-10);
    for (int c = 0; c < 6; ++c) EXPECT_NEAR(got[r][c], h[r][c], 1e-10);
  }
}

TEST(Alignment, InverseQuadraticFormAndSmallHelpers) {
  Rng rng(6);
  const Symmetric m = random_positive(rng), inverse = symmetric_inverse(m);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      double value = 0.0;
      for (int k = 0; k < 3; ++k) value += entry(m, r, k) * entry(inverse, k, c);
      EXPECT_NEAR(value, r == c ? 1.0 : 0.0, 1e-12);
    }
  }
  EXPECT_DOUBLE_EQ(squared_error({1.0, 2.0, 3.0}, {1.0, 0.5, 0.0, 2.0, 0.0, 1.0}), 20.0);
  EXPECT_EQ(largest({-3.0, 2.0}), 3.0);
  const std::vector<Vec3> points{{1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
  EXPECT_EQ(selected(points, {2, 0}), (std::vector<Vec3>{{3, 0, 0}, {1, 0, 0}}));
  EXPECT_EQ(moved({kIdentity, {1, 1, 1}}, points)[1], (Vec3{3, 1, 1}));
}

TEST(Alignment, DirectionsBelowTheThresholdDoNotMove) {
  // Eigenvectors (1, 1)/sqrt 2 and (1, -1)/sqrt 2 with the eigenvalues 3 and 1.
  const Matrix h{{2.0, 1.0}, {1.0, 2.0}};
  const auto [full, two] = solve_determined(h, {-3.0, 0.0});
  EXPECT_EQ(two, 2);
  EXPECT_NEAR(full[0], 2.0, 1e-14);
  EXPECT_NEAR(full[1], -1.0, 1e-14);
  const auto [cut, one] = solve_determined(h, {-3.0, 0.0}, 2.0);
  EXPECT_EQ(one, 1);
  EXPECT_NEAR(cut[0], 0.5, 1e-14);
  EXPECT_NEAR(cut[1], 0.5, 1e-14);
}
