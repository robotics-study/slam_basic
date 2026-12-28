#include "slam/visual_geometry/camera_model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "slam/core/factors.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_geometry {

using core::Evaluation;
using core::Matrix;
using core::Point;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// p^T B q as a row acting on (B11, B22, B13, B23, B33).
Vector form(const Vec3& p, const Vec3& q) {
  return {p[0] * q[0], p[1] * q[1], p[0] * q[2] + p[2] * q[0], p[1] * q[2] + p[2] * q[1],
          p[2] * q[2]};
}

// Measured minus predicted pixel. Variable 0 is (fx, fy, cx, cy, k1, k2), variable `view`
// is T_camera_board with a perturbation on the right.
core::Residual corner_residual(int view, const Point& corner, const Point& pixel) {
  const Vec3 target{corner.x, corner.y, 0.0};
  auto evaluate = [target, pixel](const std::vector<Vector>& values) -> Evaluation {
    const double fx = values[0][0], fy = values[0][1], cx = values[0][2], cy = values[0][3];
    const Distortion d{values[0][4], values[0][5]};
    const Pose3 pose = core::to_pose3(values[1]);
    const Vec3 p = core::act(pose, target);
    const double x = p[0] / p[2], y = p[1] / p[2];
    const auto [xd, yd] = distort(d, x, y);
    const auto [xx, xy, yy] = distortion_jacobian(d, x, y);
    const double r2 = x * x + y * y;
    Matrix lens{{-xd, 0.0, -1.0, 0.0, -(fx * x * r2), -(fx * x * r2 * r2)},
                {0.0, -yd, 0.0, -1.0, -(fy * y * r2), -(fy * y * r2 * r2)}};
    // d(u, v)/d(point in the camera frame), then the motion R rho - R [X]_x phi.
    const Rotation turned = core::multiply(pose.r, core::skew(target));
    Matrix motion;
    for (const auto& [f, gx, gy] : {Vec3{fx, xx, xy}, Vec3{fy, xy, yy}}) {
      const Vec3 g{f * gx / p[2], f * gy / p[2], -(f * (gx * x + gy * y) / p[2])};
      Vector row;
      for (size_t c = 0; c < 3; ++c) {
        row.push_back(-(g[0] * pose.r[c] + g[1] * pose.r[3 + c] + g[2] * pose.r[6 + c]));
      }
      for (size_t c = 0; c < 3; ++c) {
        row.push_back(g[0] * turned[c] + g[1] * turned[3 + c] + g[2] * turned[6 + c]);
      }
      motion.push_back(row);
    }
    return {{pixel.x - (fx * xd + cx), pixel.y - (fy * yd + cy)}, {lens, motion}};
  };
  return {{0, view}, core::diagonal({1.0, 1.0}), evaluate};
}

}  // namespace

Point distort(const Distortion& d, double x, double y) {
  const double r2 = x * x + y * y;
  const double radial = 1.0 + r2 * (d.k1 + r2 * d.k2);
  return {x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x),
          y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y};
}

std::array<double, 3> distortion_jacobian(const Distortion& d, double x, double y) {
  const double r2 = x * x + y * y;
  const double radial = 1.0 + r2 * (d.k1 + r2 * d.k2);
  const double slope = 2.0 * (d.k1 + 2.0 * r2 * d.k2);
  return {radial + slope * x * x + 2.0 * d.p1 * y + 6.0 * d.p2 * x,
          slope * x * y + 2.0 * d.p1 * x + 2.0 * d.p2 * y,
          radial + slope * y * y + 6.0 * d.p1 * y + 2.0 * d.p2 * x};
}

double radius_limit(const Distortion& d) {
  // Zeros of 1 + 3 k1 q + 5 k2 q^2 in q = r^2.
  const double a = 5.0 * d.k2, b = 3.0 * d.k1;
  if (a == 0.0) return b < 0.0 ? std::sqrt(-1.0 / b) : kInfinity;
  const double disc = b * b - 4.0 * a;
  if (disc < 0.0) return kInfinity;
  const double root = std::sqrt(disc);
  // Citardauq form 2 / (-b -+ root), free of cancellation and of a division by small k2.
  double smallest = kInfinity;
  for (double den : {-b - root, -b + root}) {
    if (den != 0.0 && 2.0 / den > 0.0) smallest = std::min(smallest, 2.0 / den);
  }
  return std::sqrt(smallest);
}

std::optional<Point> undistort(const Distortion& d, double xd, double yd) {
  double x = xd, y = yd;
  const double limit = radius_limit(d);
  if (x * x + y * y > limit * limit) {
    // A start beyond the turning point would run away from it.
    const double shrink = 0.9 * limit / std::sqrt(x * x + y * y);
    x = shrink * x;
    y = shrink * y;
  }
  for (int k = 0; k < 30; ++k) {
    const Point p = distort(d, x, y);
    const double ex = xd - p.x, ey = yd - p.y;
    const auto [xx, xy, yy] = distortion_jacobian(d, x, y);
    const double det = xx * yy - xy * xy;
    if (!(det > 0.0)) return std::nullopt;
    const double dx = (yy * ex - xy * ey) / det;
    const double dy = (xx * ey - xy * ex) / det;
    x += dx;
    y += dy;
    if (dx * dx + dy * dy <= 1e-24 * (1.0 + x * x + y * y)) {
      if (x * x + y * y <= limit * limit) return Point{x, y};
      return std::nullopt;
    }
  }
  return std::nullopt;
}

Point to_pixel(const Intrinsics& k, const Distortion& d, const Vec3& p) {
  const Point q = distort(d, p[0] / p[2], p[1] / p[2]);
  return {k.fx * q.x + k.cx, k.fy * q.y + k.cy};
}

std::vector<Point> board_corners(int cols, int rows, double square) {
  std::vector<Point> out;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      out.push_back({square * (c - 0.5 * (cols - 1)), square * (r - 0.5 * (rows - 1))});
    }
  }
  return out;
}

std::vector<Point> observe_board(const Intrinsics& k, const Distortion& d, const Pose3& board,
                                 const std::vector<Point>& corners, double sigma, core::Rng& rng) {
  std::vector<Point> out;
  for (const Point& corner : corners) {
    const Point exact = to_pixel(k, d, core::act(board, {corner.x, corner.y, 0.0}));
    const double u = exact.x + rng.gaussian(0.0, sigma);
    out.push_back({u, exact.y + rng.gaussian(0.0, sigma)});
  }
  return out;
}

std::optional<Intrinsics> intrinsics_from_homographies(const std::vector<Mat3>& views) {
  Matrix rows;
  for (const Mat3& h : views) {
    const Vec3 a{h[0], h[3], h[6]}, b{h[1], h[4], h[7]};
    rows.push_back(form(a, b));
    Vector difference = form(a, a);
    const Vector bb = form(b, b);
    for (size_t c = 0; c < 5; ++c) difference[c] -= bb[c];
    rows.push_back(difference);
  }
  // Entries of B span the square of the focal length. Scaling the columns to unit norm
  // keeps the small ones from drowning.
  Vector scale;
  for (size_t c = 0; c < 5; ++c) {
    double total = 0.0;
    for (const Vector& row : rows) total += row[c] * row[c];
    if (total == 0.0) return std::nullopt;
    scale.push_back(std::sqrt(total));
  }
  for (Vector& row : rows) {
    for (size_t c = 0; c < 5; ++c) row[c] /= scale[c];
  }
  Vector x = core::null_vector(rows);
  for (size_t c = 0; c < 5; ++c) x[c] /= scale[c];
  const double b11 = x[0], b22 = x[1], b13 = x[2], b23 = x[3], b33 = x[4];
  if (b11 == 0.0 || b22 == 0.0) return std::nullopt;
  const double lam = b33 - b13 * b13 / b11 - b23 * b23 / b22;
  if (!(lam / b11 > 0.0 && lam / b22 > 0.0)) return std::nullopt;
  return Intrinsics{std::sqrt(lam / b11), std::sqrt(lam / b22), -b13 / b11, -b23 / b22};
}

Pose3 board_pose(const Intrinsics& k, const Mat3& h) {
  auto ray = [&](size_t c) -> Vec3 {
    const double u = h[c], v = h[3 + c], w = h[6 + c];
    return {(u - k.cx * w) / k.fx, (v - k.cy * w) / k.fy, w};
  };
  Vec3 a = ray(0), b = ray(1);
  const Vec3 t = ray(2);
  const double na = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  const double nb = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  double s = 2.0 / (na + nb);
  if (t[2] < 0.0) s = -s;
  a = {s * a[0], s * a[1], s * a[2]};
  b = {s * b[0], s * b[1], s * b[2]};
  const Vec3 c{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
  const Rotation r =
      core::nearest_rotation({a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2]});
  return {r, {s * t[0], s * t[1], s * t[2]}};
}

std::optional<Calibration> calibrate(const std::vector<Point>& corners,
                                     const std::vector<std::vector<Point>>& views) {
  std::vector<Mat3> maps;
  for (const auto& pixels : views) maps.push_back(homography(corners, pixels));
  const auto start = intrinsics_from_homographies(maps);
  if (!start) return std::nullopt;
  core::Variable lens;
  lens.value = {start->fx, start->fy, start->cx, start->cy, 0.0, 0.0};
  lens.dim = 6;
  std::vector<core::Variable> variables{lens};
  std::vector<core::Residual> residuals;
  for (size_t i = 0; i < views.size(); ++i) {
    variables.push_back(core::pose3_variable(board_pose(*start, maps[i])));
    for (size_t k = 0; k < corners.size(); ++k) {
      residuals.push_back(corner_residual(static_cast<int>(i) + 1, corners[k], views[i][k]));
    }
  }
  core::Options options;
  options.max_iterations = 60;
  options.step_tolerance = 1e-7;
  const core::Result result = core::optimize(variables, residuals, options);
  const auto factor = core::factorize(core::build_system(variables, residuals, result.state));
  const int measurements = 2 * static_cast<int>(residuals.size());
  const int freedom = measurements - 6 - 6 * static_cast<int>(views.size());
  if (!factor || freedom <= 0) return std::nullopt;
  const double cost = result.history.back().cost;
  const Matrix covariance = factor->covariance(0, 0);
  const Vector& x = result.state[0];
  if (!(x[0] > 0.0 && x[1] > 0.0)) return std::nullopt;
  Calibration out;
  out.intrinsics = {x[0], x[1], x[2], x[3]};
  out.distortion = {x[4], x[5]};
  for (size_t i = 1; i < result.state.size(); ++i) {
    out.boards.push_back(core::to_pose3(result.state[i]));
  }
  out.rms = std::sqrt(cost / measurements);
  for (size_t i = 0; i < 6; ++i) out.sigma.push_back(std::sqrt(covariance[i][i] * (cost / freedom)));
  out.closed_form = *start;
  out.iterations = static_cast<int>(result.history.size()) - 1;
  return out;
}

}  // namespace slam::visual_geometry
