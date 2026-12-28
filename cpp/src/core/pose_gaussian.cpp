#include "slam/core/pose_gaussian.hpp"

#include <cmath>
#include <stdexcept>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/linalg.hpp"

namespace slam::core {

std::pair<Matrix, Matrix> motion_jacobians(const Pose& pose, const Twist& u) {
  const double c = libm_cos(pose.theta);
  const double s = libm_sin(pose.theta);
  return {
      {{1.0, 0.0, -s * u.dx - c * u.dy}, {0.0, 1.0, c * u.dx - s * u.dy}, {0.0, 0.0, 1.0}},
      {{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}},
  };
}

PoseEstimate propagate(const PoseEstimate& estimate, const Twist& u, const Matrix& q) {
  const auto [f, g] = motion_jacobians(estimate.pose, u);
  Matrix covariance = congruence(f, estimate.covariance);
  const Matrix noise = congruence(g, q);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) covariance[r][c] += noise[r][c];
  }
  return {pose_compose(estimate.pose, u), covariance};
}

Innovation innovation(const Pose& pose, const Point& landmark, double z_range, double z_bearing) {
  const Vector x{pose.x, pose.y, pose.theta};
  const Vector position{landmark.x, landmark.y};
  Matrix h = bearing_range_jacobians(x, position)[0];
  // The factors differentiate the error z - h(x), hence the sign.
  for (Vector& row : h) {
    for (double& v : row) v = -v;
  }
  return {bearing_range_error(x, position, z_range, z_bearing), h};
}

PoseEstimate correct(const PoseEstimate& estimate, const std::vector<Innovation>& seen,
                     const Vector& r) {
  if (seen.empty()) return estimate;
  const Matrix& p = estimate.covariance;
  Matrix h;
  Vector y;
  for (const Innovation& one : seen) {
    h.insert(h.end(), one.h.begin(), one.h.end());
    y.insert(y.end(), one.y.begin(), one.y.end());
  }
  const int m = static_cast<int>(y.size());
  Matrix s = congruence(h, p);
  for (int i = 0; i < m; ++i) s[i][i] += r[i % 2];
  const auto low = cholesky(s);
  // Cannot happen with r > 0 and a positive semidefinite covariance.
  if (!low) throw std::invalid_argument("the innovation covariance is not positive definite");
  Matrix gain;
  for (int i = 0; i < 3; ++i) {  // K S = P H^T, one row of K at a time
    Vector cross(m, 0.0);
    for (int j = 0; j < m; ++j) {
      for (int k = 0; k < 3; ++k) cross[j] += p[i][k] * h[j][k];
    }
    gain.push_back(solve_cholesky(*low, cross));
  }
  std::array<double, 3> step{};
  Matrix a = zeros(3, 3);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < m; ++j) step[i] += gain[i][j] * y[j];
    for (int k = 0; k < 3; ++k) {
      double total = 0.0;
      for (int j = 0; j < m; ++j) total += gain[i][j] * h[j][k];
      a[i][k] = (i == k ? 1.0 : 0.0) - total;
    }
  }
  Matrix noise = zeros(m, m);
  for (int i = 0; i < m; ++i) noise[i][i] = r[i % 2];
  Matrix covariance = congruence(a, p);
  const Matrix added = congruence(gain, noise);
  for (int i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) covariance[i][k] += added[i][k];
  }
  const Pose& x = estimate.pose;
  return {{x.x + step[0], x.y + step[1], wrap(x.theta + step[2])}, covariance};
}

std::pair<std::array<double, 3>, double> deviations(const Matrix& covariance) {
  std::array<double, 3> sd{};
  for (int i = 0; i < 3; ++i) sd[i] = std::sqrt(covariance[i][i]);
  const double scale = sd[0] * sd[1];
  return {sd, scale > 0.0 ? covariance[0][1] / scale : 0.0};
}

}  // namespace slam::core
