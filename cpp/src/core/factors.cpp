#include "slam/core/factors.hpp"

#include <cmath>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

Matrix diagonal(std::initializer_list<double> entries) {
  const int n = static_cast<int>(entries.size());
  Matrix out = zeros(n, n);
  size_t k = 0;
  for (double v : entries) {
    out[k][k] = v;
    ++k;
  }
  return out;
}

Matrix pose_information(double sigma_xy, double sigma_theta) {
  const double w_xy = 1.0 / (sigma_xy * sigma_xy);
  return diagonal({w_xy, w_xy, 1.0 / (sigma_theta * sigma_theta)});
}

Vector retract_pose(const Vector& value, const Vector& delta) {
  return {value[0] + delta[0], value[1] + delta[1], wrap(value[2] + delta[2])};
}

Variable pose_variable(const Pose& pose, bool fixed) {
  return {{pose.x, pose.y, pose.theta}, 3, retract_pose, fixed};
}

Pose3 to_pose3(const Vector& v) {
  return {{v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]}, {v[9], v[10], v[11]}};
}

Vector retract_pose3(const Vector& value, const Vector& delta) {
  const Pose3 moved = compose(to_pose3(value), se3_exp({delta[0], delta[1], delta[2]},
                                                       {delta[3], delta[4], delta[5]}));
  return pose3_variable(moved).value;
}

Variable pose3_variable(const Pose3& pose, bool fixed) {
  Vector value(pose.r.begin(), pose.r.end());
  value.insert(value.end(), pose.t.begin(), pose.t.end());
  return {value, 6, retract_pose3, fixed};
}

Variable point_variable(double x, double y) {
  Variable v;
  v.value = {x, y};
  v.dim = 2;
  return v;
}

Pose to_pose(const Vector& value) { return {value[0], value[1], value[2]}; }

Vector between_error(const Vector& xi, const Vector& xj, const Twist& z) {
  const Twist h = pose_minus(to_pose(xi), to_pose(xj));
  return {z.dx - h.dx, z.dy - h.dy, wrap(z.dtheta - h.dtheta)};
}

std::vector<Matrix> between_jacobians(const Vector& xi, const Vector& xj) {
  const double dx = xj[0] - xi[0];
  const double dy = xj[1] - xi[1];
  const double c = libm_cos(xi[2]);
  const double s = libm_sin(xi[2]);
  return {{{c, s, s * dx - c * dy}, {-s, c, c * dx + s * dy}, {0.0, 0.0, 1.0}},
          {{-c, -s, 0.0}, {s, -c, 0.0}, {0.0, 0.0, -1.0}}};
}

Residual between_residual(int i, int j, const Twist& z, const Matrix& information) {
  return {{i, j}, information, [z](const std::vector<Vector>& x) -> Evaluation {
            return {between_error(x[0], x[1], z), between_jacobians(x[0], x[1])};
          }};
}

Vector bearing_range_error(const Vector& x, const Vector& landmark, double z_range,
                           double z_bearing) {
  const double dx = landmark[0] - x[0];
  const double dy = landmark[1] - x[1];
  const double r_hat = std::sqrt(dx * dx + dy * dy);
  return {z_range - r_hat, wrap(z_bearing - wrap(std::atan2(dy, dx) - x[2]))};
}

std::vector<Matrix> bearing_range_jacobians(const Vector& x, const Vector& landmark) {
  const double dx = landmark[0] - x[0];
  const double dy = landmark[1] - x[1];
  const double r2 = dx * dx + dy * dy;
  const double r_hat = std::sqrt(r2);
  return {{{dx / r_hat, dy / r_hat, 0.0}, {-dy / r2, dx / r2, 1.0}},
          {{-dx / r_hat, -dy / r_hat}, {dy / r2, -dx / r2}}};
}

Residual bearing_range_residual(int i, int landmark, double z_range, double z_bearing,
                                const Matrix& information) {
  return {{i, landmark},
          information,
          [z_range, z_bearing](const std::vector<Vector>& x) -> Evaluation {
            return {bearing_range_error(x[0], x[1], z_range, z_bearing),
                    bearing_range_jacobians(x[0], x[1])};
          }};
}

Residual prior_residual(int i, const Pose& pose, const Matrix& information) {
  return {{i}, information, [pose](const std::vector<Vector>& x) -> Evaluation {
            return {{pose.x - x[0][0], pose.y - x[0][1], wrap(pose.theta - x[0][2])},
                    {diagonal({-1.0, -1.0, -1.0})}};
          }};
}

}  // namespace slam::core
