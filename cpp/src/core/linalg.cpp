#include "slam/core/linalg.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>

namespace slam::core {
namespace {

// Cosine of the angle between two columns below which they count as orthogonal, and size
// of a column, relative to the whole matrix, below which it is rounding noise.
constexpr double kNegligible = 1e-15;
// Quadratic convergence needs fewer than ten sweeps. The bound only guards against input
// that is not finite.
constexpr int kMaxSweeps = 40;

double dot(const Vector& x, const Vector& y) {
  double total = 0.0;
  for (size_t i = 0; i < x.size(); ++i) total += x[i] * y[i];
  return total;
}

void rotate_pair(Vector& x, Vector& y, double c, double s) {
  for (size_t i = 0; i < x.size(); ++i) {
    const double xi = x[i];
    const double yi = y[i];
    x[i] = c * xi - s * yi;
    y[i] = s * xi + c * yi;
  }
}

// A unit vector orthogonal to `basis`: the coordinate axis that the basis covers least,
// made orthogonal twice because one pass loses digits.
Vector complete(const std::vector<Vector>& basis, size_t size) {
  size_t best = 0;
  double covered = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < size; ++i) {
    double weight = 0.0;
    for (const Vector& b : basis) weight += b[i] * b[i];
    if (weight < covered) {
      best = i;
      covered = weight;
    }
  }
  Vector out(size, 0.0);
  out[best] = 1.0;
  for (int pass = 0; pass < 2; ++pass) {
    for (const Vector& b : basis) {
      const double along = dot(b, out);
      for (size_t i = 0; i < size; ++i) out[i] -= along * b[i];
    }
  }
  const double norm = std::sqrt(dot(out, out));
  for (double& x : out) x /= norm;
  return out;
}

Svd folded(const Matrix& a) {
  if (a.size() > a[0].size()) return svd(householder_qr(a, Vector(a.size(), 0.0)).first);
  return svd(a);
}

}  // namespace

Matrix transposed(const Matrix& a) {
  Matrix out(a[0].size(), Vector(a.size()));
  for (size_t r = 0; r < a.size(); ++r) {
    for (size_t c = 0; c < a[0].size(); ++c) out[c][r] = a[r][c];
  }
  return out;
}

Matrix matmul(const Matrix& a, const Matrix& b) {
  Matrix out(a.size(), Vector(b[0].size(), 0.0));
  for (size_t r = 0; r < a.size(); ++r) {
    for (size_t c = 0; c < b[0].size(); ++c) {
      for (size_t k = 0; k < b.size(); ++k) out[r][c] += a[r][k] * b[k][c];
    }
  }
  return out;
}

Matrix congruence(const Matrix& j, const Matrix& p) {
  const size_t n = j.size();
  const Matrix jp = matmul(j, p);
  Matrix out(n, Vector(n, 0.0));
  for (size_t r = 0; r < n; ++r) {
    for (size_t c = r; c < n; ++c) {
      for (size_t k = 0; k < p.size(); ++k) out[r][c] += jp[r][k] * j[c][k];
      out[c][r] = out[r][c];
    }
  }
  return out;
}

Matrix gram_covariance(const Matrix& rows) {
  const size_t n = rows.size();
  Matrix out(n, Vector(n));
  for (size_t r = 0; r < n; ++r) {
    for (size_t c = r; c < n; ++c) out[r][c] = out[c][r] = dot(rows[r], rows[c]);
  }
  return out;
}

Matrix spd_inverse(const Matrix& a) {
  const size_t n = a.size();
  const std::optional<Matrix> low = cholesky(a);
  if (!low) throw std::invalid_argument("inverse: the matrix is not positive definite");
  Matrix columns;
  for (size_t r = 0; r < n; ++r) {
    Vector unit(n, 0.0);
    unit[r] = 1.0;
    columns.push_back(solve_lower(*low, unit));
  }
  return gram_covariance(columns);
}

Matrix rows3(const Rotation& m) {
  return {{m[0], m[1], m[2]}, {m[3], m[4], m[5]}, {m[6], m[7], m[8]}};
}

Rotation flat3(const Matrix& m) {
  return {m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]};
}

double determinant(const Rotation& m) {
  return m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
         m[2] * (m[3] * m[7] - m[4] * m[6]);
}

// Rotate pairs of columns until all are orthogonal. The columns are then u_j s_j, and the
// product of the rotations is v.
Svd svd(const Matrix& a) {
  const size_t m = a.size(), n = a[0].size();
  Matrix w = transposed(a);
  Matrix v(n, Vector(n, 0.0));
  for (size_t i = 0; i < n; ++i) v[i][i] = 1.0;
  double total = 0.0;
  for (const Vector& column : w) total += dot(column, column);
  const double noise = kNegligible * kNegligible * total;
  for (int sweep = 0; sweep < kMaxSweeps; ++sweep) {
    bool rotated = false;
    for (size_t p = 0; p + 1 < n; ++p) {
      for (size_t q = p + 1; q < n; ++q) {
        const double alpha = dot(w[p], w[p]);
        const double beta = dot(w[q], w[q]);
        const double gamma = dot(w[p], w[q]);
        if (alpha <= noise || beta <= noise) continue;
        if (std::abs(gamma) <= kNegligible * std::sqrt(alpha) * std::sqrt(beta)) continue;
        rotated = true;
        const double tau = (beta - alpha) / (2.0 * gamma);
        const double root = std::sqrt(1.0 + tau * tau);
        const double t = tau >= 0.0 ? 1.0 / (tau + root) : -1.0 / (root - tau);
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        rotate_pair(w[p], w[q], c, c * t);
        rotate_pair(v[p], v[q], c, c * t);
      }
    }
    if (!rotated) break;
  }
  Vector size;
  for (const Vector& column : w) size.push_back(std::sqrt(dot(column, column)));
  std::vector<size_t> order(n);
  std::iota(order.begin(), order.end(), size_t{0});
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t i, size_t j) { return size[i] > size[j]; });
  Vector s;
  Matrix right;
  for (size_t j : order) {
    s.push_back(size[j]);
    right.push_back(v[j]);
  }
  std::vector<Vector> left;
  for (size_t k = 0; k < std::min(m, n); ++k) {
    if (s[k] * s[k] <= noise) {
      left.push_back(complete(left, m));
    } else {
      Vector column = w[order[k]];
      for (double& x : column) x /= s[k];
      left.push_back(column);
    }
  }
  return {transposed(left), s, transposed(right)};
}

Vector singular_values(const Matrix& a) { return folded(a).s; }

Matrix null_space(const Matrix& a, size_t k) {
  const Matrix v = folded(a).v;
  Matrix out(k);
  for (size_t j = 0; j < k; ++j) {
    for (const Vector& row : v) out[j].push_back(row[v.size() - 1 - j]);
  }
  return out;
}

Vector null_vector(const Matrix& a) { return null_space(a, 1)[0]; }

Rotation nearest_rotation(const Rotation& m) {
  const Svd f = svd(rows3(m));
  Matrix vt = transposed(f.v);
  const double d = determinant(flat3(matmul(f.u, vt)));
  const double sign = d >= 0.0 ? 1.0 : -1.0;
  for (double& x : vt[2]) x = sign * x;
  return flat3(matmul(f.u, vt));
}

}  // namespace slam::core
