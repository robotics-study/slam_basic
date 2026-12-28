// core/factors tests — the C++ mirror of python/tests/test_factors.py: Jacobians against
// central differences and the gauge freedom of the planar SLAM graph.

#include <cmath>
#include <functional>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/rng.hpp"

using namespace slam::core;

namespace {

using Error = std::function<Vector(const Vector&)>;
using Retract = std::function<Vector(const Vector&, const Vector&)>;

Vector random_pose(Rng& rng) {
  Vector out;
  out.push_back(rng.gaussian(0.0, 2.0));
  out.push_back(rng.gaussian(0.0, 2.0));
  out.push_back(rng.gaussian(0.0, 1.0));
  return out;
}

void expect_jacobian(const Matrix& analytic, const Error& error, const Vector& x,
                     const Retract& retract, double tol) {
  const double h = 1e-6;
  for (size_t c = 0; c < x.size(); ++c) {
    Vector d(x.size(), 0.0);
    d[c] = h;
    const Vector up = error(retract(x, d));
    d[c] = -h;
    const Vector down = error(retract(x, d));
    for (size_t r = 0; r < up.size(); ++r) {
      EXPECT_NEAR(analytic[r][c], (up[r] - down[r]) / (2.0 * h), tol);
    }
  }
}

struct Graph {
  std::vector<Variable> variables;
  std::vector<Residual> residuals;
  std::vector<Vector> state;
};

// Three poses, one landmark, deliberately inconsistent measurements.
Graph make_graph() {
  Graph g;
  for (const Pose& p : {Pose{0.0, 0.0, 0.2}, Pose{1.1, 0.3, 0.9}, Pose{1.5, 1.6, -2.0}}) {
    g.variables.push_back(pose_variable(p));
  }
  g.variables.push_back(point_variable(2.0, -1.0));
  const Matrix omega = pose_information(0.1, 0.05);
  g.residuals = {between_residual(0, 1, {1.0, 0.1, 0.5}, omega),
                 between_residual(1, 2, {0.9, 0.7, -2.5}, omega),
                 between_residual(0, 2, {1.8, 1.0, -2.0}, omega),
                 bearing_range_residual(0, 3, 2.1, -0.7, diagonal({400.0, 1000.0})),
                 bearing_range_residual(2, 3, 2.9, 0.6, diagonal({400.0, 1000.0}))};
  for (const Variable& v : g.variables) g.state.push_back(v.value);
  return g;
}

}  // namespace

TEST(Factors, BetweenJacobiansMatchCentralDifferences) {
  Rng rng(3);
  for (int n = 0; n < 20; ++n) {
    const Vector xi = random_pose(rng), xj = random_pose(rng);
    const Twist h = pose_minus(to_pose(xi), to_pose(xj));
    const Twist z{h.dx + 0.3, h.dy - 0.2, h.dtheta + 0.1};
    const auto j = between_jacobians(xi, xj);
    expect_jacobian(j[0], [&](const Vector& v) { return between_error(v, xj, z); }, xi,
                    retract_pose, 1e-8);
    expect_jacobian(j[1], [&](const Vector& v) { return between_error(xi, v, z); }, xj,
                    retract_pose, 1e-8);
  }
}

TEST(Factors, BearingRangeJacobiansMatchCentralDifferences) {
  Rng rng(4);
  for (int n = 0; n < 20; ++n) {
    const Vector x = random_pose(rng);
    const Vector lm{x[0] + 1.0 + rng.uniform01(), x[1] - 2.0 * rng.uniform01()};
    const Vector at = bearing_range_error(x, lm, 0.0, 0.0);
    const double r = -at[0], b = -at[1];
    const auto j = bearing_range_jacobians(x, lm);
    expect_jacobian(j[0], [&](const Vector& v) { return bearing_range_error(v, lm, r, b); }, x,
                    retract_pose, 1e-7);
    expect_jacobian(j[1], [&](const Vector& v) { return bearing_range_error(x, v, r, b); }, lm,
                    add, 1e-7);
  }
}

TEST(Factors, ErrorsVanishAtExactMeasurementsAndWrap) {
  const Pose a{1.0, -2.0, 3.0};
  const Twist u{0.5, 0.25, 0.4};
  const Pose b = pose_compose(a, u);  // the heading passes pi here
  for (double e : between_error({a.x, a.y, a.theta}, {b.x, b.y, b.theta}, u)) {
    EXPECT_NEAR(e, 0.0, 1e-15);
  }
  // Predicted -3.1 against measured 3.1 is an error of 0.083, not 6.2.
  EXPECT_NEAR(between_error({0.0, 0.0, 0.0}, {0.0, 0.0, -3.1}, {0.0, 0.0, 3.1})[2],
              6.2 - 2.0 * kPi, 1e-12);
  const Residual prior = prior_residual(0, {1.0, 2.0, 3.1}, diagonal({1.0, 1.0, 1.0}));
  EXPECT_NEAR(prior.evaluate({{0.5, 2.5, -3.1}}).e[2], 6.2 - 2.0 * kPi, 1e-12);
}

TEST(Factors, GaugeFreedomIsTheNullSpaceOfH) {
  const Graph g = make_graph();
  const System system = build_system(g.variables, g.residuals, g.state);
  const auto [h, b] = system.dense();
  // Translations along x and y, and the rotation about the origin, of every variable.
  std::vector<Vector> basis(3);
  for (const Vector& v : g.state) {
    const Vector rows[3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-v[1], v[0], 1.0}};
    for (size_t k = 0; k < 3; ++k) {
      for (size_t c = 0; c < v.size(); ++c) basis[k].push_back(rows[k][c]);
    }
  }
  double scale = 0.0;
  for (const Vector& row : h) {
    for (double v : row) scale = std::max(scale, std::abs(v));
  }
  for (const Vector& n : basis) {
    for (const Vector& row : h) {
      double s = 0.0;
      for (size_t c = 0; c < row.size(); ++c) s += row[c] * n[c];
      EXPECT_LT(std::abs(s), 1e-12 * scale);
    }
  }
  EXPECT_FALSE(factorize(system).has_value());
}

TEST(Factors, OnePriorRemovesTheGaugeFreedom) {
  Graph g = make_graph();
  g.residuals.push_back(prior_residual(0, {0.0, 0.0, 0.2}, pose_information(0.01, 0.01)));
  const auto factor = factorize(build_system(g.variables, g.residuals, g.state));
  ASSERT_TRUE(factor.has_value());
  const Matrix cov = factor->covariance(0, 0);
  for (size_t k = 0; k < 3; ++k) EXPECT_NEAR(cov[k][k], 1e-4, 1e-10);
}
