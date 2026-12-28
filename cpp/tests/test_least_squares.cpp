// core/least_squares tests - the C++ mirror of python/tests/test_least_squares.py:
// closed forms and identities, and pinned doubles that are identical in both languages.

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/least_squares.hpp"
#include "slam/core/libm.hpp"

namespace {

using namespace slam::core;

Matrix identity(int n) {
  Matrix out = zeros(n, n);
  for (int i = 0; i < n; ++i) out[i][i] = 1.0;
  return out;
}

// e = sum J_k x_k - z.
Residual linear(std::vector<int> keys, std::vector<Matrix> jacobians, Vector z, Matrix info) {
  auto evaluate = [jacobians, z](const std::vector<Vector>& values) {
    Evaluation out;
    for (double x : z) out.e.push_back(-x);
    for (size_t k = 0; k < jacobians.size(); ++k) {
      for (size_t r = 0; r < z.size(); ++r) {
        for (size_t c = 0; c < values[k].size(); ++c) out.e[r] += jacobians[k][r][c] * values[k][c];
      }
    }
    out.jacobians = jacobians;
    return out;
  };
  return {std::move(keys), std::move(info), evaluate};
}

struct Problem {
  std::vector<Variable> variables;
  std::vector<Residual> residuals;
  std::vector<Vector> state() const {
    std::vector<Vector> out;
    for (const Variable& v : variables) out.push_back(v.value);
    return out;
  }
};

// Blocks of size 3, 2, 1, 2 in a ring, entries that are exact in binary.
Problem mixed_problem(int fixed = -1) {
  const std::vector<int> dims{3, 2, 1, 2};
  Problem p;
  for (int i = 0; i < 4; ++i) {
    Variable v{Vector(dims[i], 0.0), dims[i]};
    v.fixed = i == fixed;
    p.variables.push_back(v);
    p.residuals.push_back(linear({i}, {identity(dims[i])}, Vector(dims[i], 0.5), identity(dims[i])));
  }
  const std::vector<std::pair<int, int>> edges{{0, 1}, {1, 2}, {3, 2}, {3, 0}};
  for (int n = 0; n < 4; ++n) {
    std::vector<Matrix> jacobians;
    for (int a = 0; a < 2; ++a) {
      const int k = a == 0 ? edges[n].first : edges[n].second;
      Matrix j = zeros(2, dims[k]);
      for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < dims[k]; ++c) j[r][c] = ((7 * n + 3 * r + 5 * c + 11 * a) % 13 - 6) / 8.0;
      }
      jacobians.push_back(j);
    }
    p.residuals.push_back(linear({edges[n].first, edges[n].second}, jacobians, {1.0 + n, -0.25 * n},
                                 {{4.0, 1.0}, {1.0, 2.0}}));
  }
  return p;
}

// e = atan(x): Gauss-Newton is Newton's root finding, which diverges for |x| > 1.3917.
Problem curve(double x0) {
  auto evaluate = [](const std::vector<Vector>& v) {
    const double x = v[0][0];
    return Evaluation{{std::atan2(x, 1.0)}, {{{1.0 / (1.0 + x * x)}}}};
  };
  return {{Variable{{x0}, 1}}, {Residual{{0}, {{1.0}}, evaluate}}};
}

Options gauss_newton() {
  Options o;
  o.method = Method::GaussNewton;
  return o;
}

}  // namespace

TEST(LeastSquares, CholeskyAndQrAgreeAndQrKeepsWhatTheNormalEquationsLose) {
  const Matrix a{{1.0, 2.0}, {3.0, -1.0}, {0.5, 4.0}};
  const Vector b{1.0, 2.0, 3.0};
  const Matrix ata{{10.25, 1.0}, {1.0, 21.0}};
  const auto low = cholesky(ata);
  ASSERT_TRUE(low);
  const Vector x = solve_cholesky(*low, {8.5, 12.0});
  const auto [r, qtb] = householder_qr(a, b);
  const Vector y = solve_upper(r, qtb);
  EXPECT_NEAR(x[0], y[0], 1e-14);
  EXPECT_NEAR(x[1], y[1], 1e-14);

  const double eps = 1e-8;  // 1 + eps^2 rounds to 1 (Laeuchli's matrix)
  EXPECT_FALSE(cholesky({{1.0 + eps * eps, 1.0}, {1.0, 1.0 + eps * eps}}));
  const auto [r2, qtb2] = householder_qr({{1.0, 1.0}, {eps, 0.0}, {0.0, eps}}, {2.0, eps, eps});
  EXPECT_NEAR(solve_upper(r2, qtb2)[0], 1.0, 1e-7);
  const auto [r3, qtb3] = householder_qr({{0.0, 3.0}, {0.0, 4.0}}, {1.0, 2.0});
  EXPECT_EQ(r3, (Matrix{{0.0, 3.0}, {0.0, -4.0}}));
  EXPECT_EQ(qtb3, (Vector{1.0, -2.0}));
}

TEST(LeastSquares, FactorInvertsThePermutedSystem) {
  const Problem p = mixed_problem();
  const System system = build_system(p.variables, p.residuals, p.state());
  EXPECT_EQ(system.pairs(), (std::vector<std::pair<int, int>>{{0, 1}, {0, 3}, {1, 2}, {2, 3}}));
  EXPECT_EQ(system.h(0, 2), zeros(3, 1));
  EXPECT_EQ(system.h(1, 0)[1][2], system.h(0, 1)[2][1]);
  for (const std::vector<int>& order : {std::vector<int>{0, 1, 2, 3}, {2, 0, 3, 1}, {3, 2, 1, 0}}) {
    const auto factor = factorize(system, order);
    ASSERT_TRUE(factor);
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        for (int r = 0; r < system.dims[i]; ++r) {
          for (int c = 0; c < system.dims[j]; ++c) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
              for (int m = 0; m < system.dims[k]; ++m) {
                s += system.h(i, k)[r][m] * factor->covariance(k, j)[m][c];
              }
            }
            EXPECT_NEAR(s, i == j && r == c ? 1.0 : 0.0, 1e-12);
          }
        }
      }
    }
  }
}

TEST(LeastSquares, FillInDependsOnTheEliminationOrder) {
  Problem p;
  const Matrix one{{1.0}};
  for (int i = 0; i < 5; ++i) {
    p.variables.push_back(Variable{{0.0}, 1});
    p.residuals.push_back(linear({i}, {one}, {0.0}, one));
  }
  for (int i = 1; i < 5; ++i) p.residuals.push_back(linear({0, i}, {{{-1.0}}, one}, {1.0}, one));
  const System system = build_system(p.variables, p.residuals, p.state());
  const auto hub_first = factorize(system);
  const auto hub_last = factorize(system, std::vector<int>{1, 2, 3, 4, 0});
  ASSERT_TRUE(hub_first && hub_last);
  EXPECT_EQ(hub_first->nnz, 15);
  EXPECT_EQ(hub_first->fill.size(), 6u);
  EXPECT_EQ(hub_last->nnz, 9);
  EXPECT_TRUE(hub_last->fill.empty());
}

TEST(LeastSquares, OneStepSolvesALinearProblem) {
  const Problem p = mixed_problem(1);
  for (Linear solver : {Linear::Sparse, Linear::Dense}) {
    Options o = gauss_newton();
    o.linear = solver;
    o.order = std::vector<int>{3, 0, 2};
    const Result result = optimize(p.variables, p.residuals, o);
    EXPECT_EQ(result.status, Status::Converged);
    EXPECT_EQ(result.history.size(), 3u);
    EXPECT_EQ(result.state[1], (Vector{0.0, 0.0}));
    const System system = build_system(p.variables, p.residuals, result.state);
    for (int v : system.free) {
      for (double g : system.b[v]) EXPECT_NEAR(g, 0.0, 1e-12);
    }
  }
}

TEST(LeastSquares, DampingConvergesWhereGaussNewtonDiverges) {
  const Problem inside = curve(1.0);
  const Result near = optimize(inside.variables, inside.residuals, gauss_newton());
  EXPECT_EQ(near.status, Status::Converged);
  EXPECT_NEAR(near.history[1].state[0][0], 1.0 - std::acos(-1.0) / 2.0, 1e-15);
  const Problem outside = curve(1.5);
  // The iterates grow until 1 / (1 + x^2)^2 underflows, which leaves H = 0.
  const Result lost = optimize(outside.variables, outside.residuals, gauss_newton());
  EXPECT_EQ(lost.status, Status::Singular);
  EXPECT_GT(std::abs(lost.state[0][0]), 1e6);
  const Result damped = optimize(outside.variables, outside.residuals);
  EXPECT_EQ(damped.status, Status::Converged);
  EXPECT_NEAR(damped.state[0][0], 0.0, 1e-8);
  bool rejected = false;
  for (size_t i = 1; i < damped.history.size(); ++i) {
    EXPECT_LE(damped.history[i].cost, damped.history[i - 1].cost);
    if (!damped.history[i].accepted) {
      rejected = true;
      EXPECT_EQ(damped.history[i].state, damped.history[i - 1].state);
    }
  }
  EXPECT_TRUE(rejected);
}

TEST(LeastSquares, FreeGaugeIsSingularForGaussNewtonOnly) {
  const Matrix one{{1.0}};
  std::vector<Variable> variables{{{0.0}, 1}, {{5.0}, 1}};
  const std::vector<Residual> residuals{linear({0, 1}, {{{-1.0}}, one}, {1.0}, one)};
  Options o = gauss_newton();
  EXPECT_EQ(optimize(variables, residuals, o).status, Status::Singular);
  o.linear = Linear::Dense;
  EXPECT_EQ(optimize(variables, residuals, o).status, Status::Singular);
  const Result damped = optimize(variables, residuals);
  EXPECT_NEAR(damped.state[1][0] - damped.state[0][0], 1.0, 1e-6);
  variables.push_back({{0.0}, 1});
  EXPECT_EQ(optimize(variables, residuals).status, Status::Singular);
}

TEST(LeastSquares, IncrementSmallerThanTheValueOnTheCircle) {
  const std::vector<std::pair<double, double>> qs{{1.0, 0.0}, {0.0, 2.0}, {-1.0, 0.5}};
  const std::vector<std::pair<double, double>> ps{{0.7, 0.75}, {-1.3, 1.45}, {-1.05, -0.3}};
  Variable rotation{{1.0, 0.0}, 1, [](const Vector& v, const Vector& d) {
                      const double c = libm_cos(d[0]);
                      const double s = libm_sin(d[0]);
                      return Vector{v[0] * c - v[1] * s, v[1] * c + v[0] * s};
                    }};
  std::vector<Residual> residuals;
  double num = 0.0, den = 0.0;
  for (size_t i = 0; i < qs.size(); ++i) {
    const auto q = qs[i];
    const auto p = ps[i];
    num += q.first * p.second - q.second * p.first;
    den += q.first * p.first + q.second * p.second;
    residuals.push_back({{0}, identity(2), [q, p](const std::vector<Vector>& v) {
                           const double x = v[0][0] * q.first - v[0][1] * q.second;
                           const double y = v[0][1] * q.first + v[0][0] * q.second;
                           return Evaluation{{p.first - x, p.second - y}, {{{y}, {-x}}}};
                         }});
  }
  const Result result = optimize({rotation}, residuals);
  EXPECT_EQ(result.status, Status::Converged);
  EXPECT_NEAR(std::atan2(result.state[0][1], result.state[0][0]), std::atan2(num, den), 1e-8);
}

TEST(LeastSquares, WeightsAreRecomputedBeforeEachLinearization) {
  const Matrix one{{1.0}};
  std::vector<Residual> residuals;
  for (double z : {0.0, 0.0, 9.0}) residuals.push_back(linear({0}, {one}, {z}, one));
  int calls = 0;
  const WeightFn huber = [&calls](int k, const Vector& chi2) {
    EXPECT_EQ(k, calls++);
    Vector w;
    for (double s : chi2) w.push_back(s <= 1.0 ? 1.0 : 1.0 / std::sqrt(s));
    return w;
  };
  const Result result = optimize({Variable{{3.0}, 1}}, residuals, gauss_newton(), huber);
  EXPECT_EQ(result.status, Status::Converged);
  EXPECT_NEAR(result.state[0][0], 0.5, 1e-7);
}

TEST(LeastSquares, NonFiniteValuesEndTheIteration) {
  const Residual explode{{0}, {{1.0}}, [](const std::vector<Vector>& v) {
                           const double inf = std::numeric_limits<double>::infinity();
                           return Evaluation{{v[0][0] == 0.0 ? 1.0 : inf}, {{{1.0}}}};
                         }};
  const Residual steep{{0}, {{1.0}}, [](const std::vector<Vector>&) {
                         return Evaluation{{1e200}, {{{1e-150}}}};
                       }};
  const std::vector<Variable> start{{{0.0}, 1}};
  EXPECT_EQ(optimize(start, {explode}, gauss_newton()).status, Status::Diverged);
  EXPECT_EQ(optimize(start, {steep}, gauss_newton()).status, Status::Diverged);
  EXPECT_FALSE(optimize(start, {explode}).history.back().accepted);
  Options fine;
  fine.step_tolerance = 1e-30;
  EXPECT_EQ(optimize(start, {explode}, fine).status, Status::Diverged);
}

TEST(LeastSquares, IllFormedProblemsAreRejected) {
  const Problem p = mixed_problem();
  const Matrix one{{1.0}};
  for (int other : {0, 7}) {
    EXPECT_THROW(build_system(p.variables, {linear({0, other}, {one, one}, {0.0}, one)}, p.state()),
                 std::invalid_argument);
  }
  EXPECT_THROW(factorize(build_system(p.variables, p.residuals, p.state()), std::vector<int>{0, 1}),
               std::invalid_argument);
  EXPECT_THROW(optimize(p.variables, p.residuals, {}, [](int, const Vector&) { return Vector{1.0}; }),
               std::invalid_argument);
  Options o;
  o.max_iterations = -1;
  EXPECT_THROW(optimize(p.variables, p.residuals, o), std::invalid_argument);
  o = Options{};
  o.lambda_init = 0.0;
  EXPECT_THROW(optimize(p.variables, p.residuals, o), std::invalid_argument);
}

TEST(LeastSquares, PinnedDoublesSharedWithPython) {
  const Problem p = mixed_problem();
  Options o;
  o.order = std::vector<int>{2, 0, 3, 1};
  o.max_iterations = 3;
  o.lambda_init = 0.5;
  const Result result = optimize(p.variables, p.residuals, o, [](int, const Vector& chi2) {
    Vector w;
    for (double s : chi2) w.push_back(1.0 / (1.0 + s));
    return w;
  });
  Vector flat, cost;
  std::vector<int> nnz;
  for (const Vector& block : result.state) flat.insert(flat.end(), block.begin(), block.end());
  for (const Iteration& it : result.history) {
    cost.push_back(it.cost);
    nnz.push_back(it.nnz);
  }
  EXPECT_EQ(flat, (Vector{-0.580987484832435, 0.7694871929244343, 0.3411600953611416,
                          0.7528744631542391, 0.6750162100213749, 0.6797386399464166,
                          0.3447893697007335, 0.2954626274277271}));
  EXPECT_EQ(cost, (Vector{4.987605067483733, 3.3426440269040394, 3.736557628607332,
                          3.933989297756561}));
  EXPECT_EQ(nnz, (std::vector<int>{0, 33, 33, 33}));
}
