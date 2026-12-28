#include "slam/core/error_state.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {
namespace {

// A remaining variance below this fraction of the original one is rounding noise.
constexpr double kRankTolerance = 1e-12;

// blockdiag(j, I) m
Matrix turn_rows(const Rotation& j, const Matrix& m) {
  Matrix out = m;
  for (size_t i = 0; i < 3; ++i) {
    for (size_t c = 0; c < m[0].size(); ++c) {
      out[i][c] = j[3 * i] * m[0][c] + j[3 * i + 1] * m[1][c] + j[3 * i + 2] * m[2][c];
    }
  }
  return out;
}

Vector times(const Matrix& m, const Vector& v) {
  Vector out;
  for (const Vector& row : m) {
    double s = 0.0;
    for (size_t k = 0; k < v.size(); ++k) s += row[k] * v[k];
    out.push_back(s);
  }
  return out;
}

// Minimizer of |y|^2 + |r + H back - H L y|^2 with L = `root`, in the form
// delta = L y - back, and its covariance L (I + L^T lam L)^-1 L^T. Unlike a form with the
// inverse of the prior covariance, it also holds for a singular one.
std::pair<Vector, Matrix> solve(const Matrix& root, const Information& info, const Vector& back) {
  const size_t n = root.size();
  const Matrix by_column = transposed(root);
  Matrix m = congruence(by_column, info.lam);
  for (size_t i = 0; i < n; ++i) m[i][i] += 1.0;
  const std::optional<Matrix> factor = cholesky(m);
  if (!factor) throw std::invalid_argument("error state: the information matrix is not finite");
  const Vector shifted = times(info.lam, back);
  Vector rhs(n);
  for (size_t i = 0; i < n; ++i) rhs[i] = info.b[i] + shifted[i];
  const Vector y = solve_cholesky(*factor, times(by_column, rhs));
  Vector delta = times(root, y);
  for (size_t i = 0; i < n; ++i) delta[i] -= back[i];
  Matrix half;
  for (const Vector& row : root) half.push_back(solve_lower(*factor, row));
  return {std::move(delta), gram_covariance(half)};
}

}  // namespace

InertialState plus(const InertialState& x, const Vector& d) {
  InertialState out;
  out.nav.r = multiply(x.nav.r, so3_exp({d[0], d[1], d[2]}));
  for (size_t i = 0; i < 3; ++i) {
    out.nav.p[i] = x.nav.p[i] + d[3 + i];
    out.nav.v[i] = x.nav.v[i] + d[6 + i];
    out.bias.gyro[i] = x.bias.gyro[i] + d[9 + i];
    out.bias.accel[i] = x.bias.accel[i] + d[12 + i];
    out.gravity[i] = x.gravity[i] + d[15 + i];
  }
  return out;
}

Vector minus(const InertialState& y, const InertialState& x) {
  const Vec3 turn = so3_log(multiply(transpose(x.nav.r), y.nav.r));
  Vector out(kErrorDim);
  for (size_t i = 0; i < 3; ++i) {
    out[i] = turn[i];
    out[3 + i] = y.nav.p[i] - x.nav.p[i];
    out[6 + i] = y.nav.v[i] - x.nav.v[i];
    out[9 + i] = y.bias.gyro[i] - x.bias.gyro[i];
    out[12 + i] = y.bias.accel[i] - x.bias.accel[i];
    out[15 + i] = y.gravity[i] - x.gravity[i];
  }
  return out;
}

Belief propagate(const Belief& belief, const ImuSample& a, const ImuSample& b,
                 const ImuNoise& noise) {
  const InertialState& x = belief.state;
  const double dt = b.stamp - a.stamp;
  const Motion motion = unbiased_mean(a, b, x.bias);
  const Transition step = linearize(x.nav.r, motion, dt);
  return {{advance(x.nav, motion, x.gravity, dt), x.bias, x.gravity},
          propagate_covariance(step, belief.cov, noise)};
}

Matrix square_root(const Matrix& p) {
  const size_t n = p.size();
  Matrix low(n, Vector(n, 0.0));
  for (size_t j = 0; j < n; ++j) {
    double s = p[j][j];
    for (size_t k = 0; k < j; ++k) s -= low[j][k] * low[j][k];
    if (!(s > kRankTolerance * p[j][j])) continue;
    low[j][j] = std::sqrt(s);
    for (size_t i = j + 1; i < n; ++i) {
      s = p[i][j];
      for (size_t k = 0; k < j; ++k) s -= low[i][k] * low[j][k];
      low[i][j] = s / low[j][j];
    }
  }
  return low;
}

Matrix reset(const Matrix& cov, const Vec3& dtheta) {
  const Rotation g = so3_left_jacobian({-dtheta[0], -dtheta[1], -dtheta[2]});
  Matrix full = turn_rows(g, transposed(turn_rows(g, cov)));
  for (size_t r = 0; r < full.size(); ++r) {
    for (size_t c = 0; c < r; ++c) full[r][c] = full[c][r];
  }
  return full;
}

Update iterated_update(const Belief& belief, const Measure& measure, int iterations,
                       double tolerance) {
  const Matrix root = square_root(belief.cov);
  InertialState x = belief.state;
  Update out{belief, {x}, false};
  for (int k = 0; k < iterations && !out.converged; ++k) {
    const Vector e = minus(x, belief.state);
    // d(x [+] delta [-] prior) / d(delta) = blockdiag(Jr^-1(e_theta), I) =: J. The prior seen
    // from x has the covariance J^-1 P J^-T and the mean -J^-1 e.
    const Rotation jr = so3_left_jacobian({-e[0], -e[1], -e[2]});
    Vector back = e;
    const Vec3 turned = rotate(jr, {e[0], e[1], e[2]});
    std::copy(turned.begin(), turned.end(), back.begin());
    auto [delta, cov] = solve(turn_rows(jr, root), measure(x), back);
    x = plus(x, delta);
    out.iterates.push_back(x);
    out.belief = {x, reset(cov, {delta[0], delta[1], delta[2]})};
    double largest = 0.0;
    for (double d : delta) largest = std::max(largest, std::abs(d));
    out.converged = largest <= tolerance;
  }
  return out;
}

}  // namespace slam::core
