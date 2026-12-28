#include "slam/core/alignment.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

namespace {

// Cyclic Jacobi converges quadratically; six sweeps reach rounding error for 3x3 matrices.
constexpr int kSweeps = 6;

Vec3 product(const Symmetric& m, const Vec3& x) {
  return {m[0] * x[0] + m[1] * x[1] + m[2] * x[2], m[1] * x[0] + m[3] * x[1] + m[4] * x[2],
          m[2] * x[0] + m[4] * x[1] + m[5] * x[2]};
}

Vec3 crossed(const Vec3& y, const Vec3& x) {
  return {y[1] * x[2] - y[2] * x[1], y[2] * x[0] - y[0] * x[2], y[0] * x[1] - y[1] * x[0]};
}

}  // namespace

std::vector<Vec3> moved(const Pose3& pose, const std::vector<Vec3>& points) {
  std::vector<Vec3> out;
  out.reserve(points.size());
  for (const Vec3& p : points) out.push_back(act(pose, p));
  return out;
}

std::vector<Vec3> selected(const std::vector<Vec3>& all, const std::vector<int>& index) {
  std::vector<Vec3> out;
  out.reserve(index.size());
  for (int i : index) out.push_back(all[i]);
  return out;
}

Shape shape(const std::vector<Vec3>& points, const std::vector<Neighbor>& neighbors) {
  const double k = static_cast<double>(neighbors.size());
  Shape out;
  for (const Neighbor& n : neighbors) {
    for (int i = 0; i < 3; ++i) out.mean[i] += points[n.index][i];
  }
  for (double& v : out.mean) v /= k;
  Symmetric covariance{};
  for (const Neighbor& n : neighbors) {
    const Vec3& p = points[n.index];
    const Symmetric o = outer({p[0] - out.mean[0], p[1] - out.mean[1], p[2] - out.mean[2]});
    for (int i = 0; i < 6; ++i) covariance[i] += o[i];
  }
  for (double& v : covariance) v /= k;
  std::tie(out.values, out.axes) = symmetric_eigen(covariance);
  return out;
}

std::pair<Vec3, std::array<Vec3, 3>> symmetric_eigen(const Symmetric& m) {
  double a[3][3] = {{m[0], m[1], m[2]}, {m[1], m[3], m[4]}, {m[2], m[4], m[5]}};
  std::array<Vec3, 3> v{{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  for (int sweep = 0; sweep < kSweeps; ++sweep) {
    for (const auto& [p, q] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}}) {
      const double off = a[p][q];
      if (off == 0.0) continue;
      const double tau = (a[q][q] - a[p][p]) / (2.0 * off);
      const double root = std::sqrt(1.0 + tau * tau);
      const double t = tau >= 0.0 ? 1.0 / (tau + root) : -1.0 / (root - tau);
      const double c = 1.0 / std::sqrt(1.0 + t * t);
      const double s = c * t;
      const int o = 3 - p - q;
      const double ap = a[o][p];
      const double aq = a[o][q];
      a[o][p] = a[p][o] = c * ap - s * aq;
      a[o][q] = a[q][o] = s * ap + c * aq;
      a[p][p] -= t * off;
      a[q][q] += t * off;
      a[p][q] = a[q][p] = 0.0;
      for (int k = 0; k < 3; ++k) {
        const double vp = v[p][k];
        const double vq = v[q][k];
        v[p][k] = c * vp - s * vq;
        v[q][k] = s * vp + c * vq;
      }
    }
  }
  std::array<int, 3> order{0, 1, 2};
  std::stable_sort(order.begin(), order.end(), [&](int i, int j) { return a[i][i] > a[j][j]; });
  Vec3 values{};
  std::array<Vec3, 3> axes{};
  for (int k = 0; k < 3; ++k) {
    values[k] = a[order[k]][order[k]];
    axes[k] = v[order[k]];
  }
  return {values, axes};
}

Symmetric outer(const Vec3& n) {
  return {n[0] * n[0], n[0] * n[1], n[0] * n[2], n[1] * n[1], n[1] * n[2], n[2] * n[2]};
}

Symmetric symmetric_inverse(const Symmetric& m) {
  const auto [a, b, c, d, e, f] = m;
  const double aa = d * f - e * e;
  const double ab = c * e - b * f;
  const double ac = b * e - c * d;
  const double det = a * aa + b * ab + c * ac;
  return {aa / det,
          ab / det,
          ac / det,
          (a * f - c * c) / det,
          (b * c - a * e) / det,
          (a * d - b * b) / det};
}

double squared_error(const Vec3& e, const Symmetric& m) {
  const Vec3 f = product(m, e);
  return e[0] * f[0] + e[1] * f[1] + e[2] * f[2];
}

double length(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

void NormalEquations::add(const Vec3& y, const Vec3& e, const Symmetric& m, double w) {
  Symmetric scaled{};
  for (int k = 0; k < 6; ++k) scaled[k] = w * m[k];
  const Vec3 force = product(scaled, e);
  // Row r of -M [y]_x is y x (row r of M); the lower right block is [y]_x M [y]_x^T.
  const std::array<Vec3, 3> corner{crossed(y, {scaled[0], scaled[1], scaled[2]}),
                                   crossed(y, {scaled[1], scaled[3], scaled[4]}),
                                   crossed(y, {scaled[2], scaled[4], scaled[5]})};
  int at = 0;
  for (double v : scaled) total_[at++] += v;
  for (const Vec3& row : corner) {
    for (double v : row) total_[at++] += v;
  }
  for (int c = 0; c < 3; ++c) {
    const Vec3 lower = crossed(y, {corner[0][c], corner[1][c], corner[2][c]});
    for (int k = c; k < 3; ++k) total_[at++] += lower[k];
  }
  for (double v : force) total_[at++] += v;
  for (double v : crossed(y, force)) total_[at++] += v;
}

Matrix NormalEquations::h() const {
  Matrix h = zeros(6, 6);
  int k = 0;
  for (int r = 0; r < 3; ++r) {
    for (int c = r; c < 3; ++c, ++k) {
      h[r][c] = h[c][r] = total_[k];
      h[r + 3][c + 3] = h[c + 3][r + 3] = total_[15 + k];
    }
    for (int c = 0; c < 3; ++c) h[r][c + 3] = h[c + 3][r] = total_[6 + 3 * r + c];
  }
  return h;
}

std::pair<Vector, int> solve_determined(const Matrix& h, const Vector& b, double minimum) {
  const Svd factors = svd(h);
  const int n = static_cast<int>(b.size());
  // Relative to the largest eigenvalue, below this only rounding noise is left.
  const double floor = std::max(minimum, 1e-12 * factors.s[0]);
  Vector x(n, 0.0);
  int rank = 0;
  for (int k = 0; k < n; ++k) {
    if (factors.s[k] <= floor) break;
    ++rank;
    double along = 0.0;
    for (int i = 0; i < n; ++i) along += factors.v[i][k] * b[i];
    for (int i = 0; i < n; ++i) x[i] -= factors.v[i][k] * (along / factors.s[k]);
  }
  return {x, rank};
}

Pose3 step_pose(const Vector& x) { return se3_exp({x[0], x[1], x[2]}, {x[3], x[4], x[5]}); }

double largest(const Vector& x) {
  double out = 0.0;
  for (double v : x) out = std::max(out, std::abs(v));
  return out;
}

}  // namespace slam::core
