#include "slam/visual_geometry/triangulation.hpp"

#include <cmath>
#include <limits>

#include "slam/core/factors.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_geometry {

using core::CameraConfig;
using core::Evaluation;
using core::Matrix;
using core::Pixel;
using core::Point;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

// Homogeneous scale, relative to the unit null vector, below which the rays are parallel
// to working precision.
constexpr double kAtInfinity = 1e-12;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

// Measured minus predicted pixel as a function of the world point.
core::Residual reprojection(const Pose3& pose, const CameraConfig& camera, const Pixel& pixel) {
  auto evaluate = [pose, camera, pixel](const std::vector<Vector>& values) -> Evaluation {
    const Vec3 p = core::act_inverse(pose, {values[0][0], values[0][1], values[0][2]});
    const Pixel seen = core::project(camera, p);
    Matrix rows;
    for (const Vector& j : core::projection_jacobian(camera, p)) {
      const Vec3 row = core::rotate(pose.r, {-j[0], -j[1], -j[2]});
      rows.push_back({row[0], row[1], row[2]});
    }
    return {{pixel.u - seen.u, pixel.v - seen.v}, {rows}};
  };
  return {{0}, core::diagonal({1.0, 1.0}), evaluate};
}

}  // namespace

std::optional<Vec3> triangulate(const std::vector<Pose3>& cameras,
                                const std::vector<Point>& points) {
  Matrix rows;
  for (size_t i = 0; i < cameras.size(); ++i) {
    const Pose3 world = core::inverse(cameras[i]);
    const Rotation& r = world.r;
    const Vec3& t = world.t;
    const double image[2] = {points[i].x, points[i].y};
    for (size_t k = 0; k < 2; ++k) {
      const double a = image[k];
      rows.push_back({a * r[6] - r[3 * k], a * r[7] - r[3 * k + 1], a * r[8] - r[3 * k + 2],
                      a * t[2] - t[k]});
    }
  }
  const Vector x = core::null_vector(rows);
  if (std::abs(x[3]) < kAtInfinity) return std::nullopt;
  return Vec3{x[0] / x[3], x[1] / x[3], x[2] / x[3]};
}

Vec3 refine(const std::vector<Pose3>& cameras, const CameraConfig& camera,
            const std::vector<Pixel>& pixels, const Vec3& start) {
  std::vector<core::Residual> residuals;
  for (size_t i = 0; i < cameras.size(); ++i) {
    residuals.push_back(reprojection(cameras[i], camera, pixels[i]));
  }
  core::Variable point;
  point.value = {start[0], start[1], start[2]};
  point.dim = 3;
  core::Options options;
  options.step_tolerance = 1e-9;
  const Vector found = core::optimize({point}, residuals, options).state[0];
  return {found[0], found[1], found[2]};
}

double reprojection_error(const std::vector<Pose3>& cameras, const CameraConfig& camera,
                          const std::vector<Pixel>& pixels, const Vec3& point) {
  double total = 0.0;
  for (size_t i = 0; i < cameras.size(); ++i) {
    const Pixel seen = core::project(camera, core::act_inverse(cameras[i], point));
    const double du = pixels[i].u - seen.u, dv = pixels[i].v - seen.v;
    total += du * du + dv * dv;
  }
  return std::sqrt(total / static_cast<double>(2 * cameras.size()));
}

std::optional<Matrix> point_covariance(const std::vector<Pose3>& cameras,
                                       const CameraConfig& camera, double sigma,
                                       const Vec3& point) {
  Matrix information = core::zeros(3, 3);
  for (const Pose3& pose : cameras) {
    for (const Vector& row :
         core::projection_jacobian(camera, core::act_inverse(pose, point))) {
      const Vec3 j = core::rotate(pose.r, {row[0], row[1], row[2]});
      for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) information[r][c] += j[r] * j[c] / (sigma * sigma);
      }
    }
  }
  const auto low = core::cholesky(information);
  if (!low) return std::nullopt;
  Matrix columns;
  for (size_t c = 0; c < 3; ++c) {
    Vector unit(3, 0.0);
    unit[c] = 1.0;
    columns.push_back(core::solve_cholesky(*low, unit));
  }
  return core::transposed(columns);
}

double parallax(const Pose3& first, const Pose3& second, const Vec3& point) {
  const Vec3 a{point[0] - first.t[0], point[1] - first.t[1], point[2] - first.t[2]};
  const Vec3 b{point[0] - second.t[0], point[1] - second.t[1], point[2] - second.t[2]};
  const double x = a[1] * b[2] - a[2] * b[1];
  const double y = a[2] * b[0] - a[0] * b[2];
  const double z = a[0] * b[1] - a[1] * b[0];
  return std::atan2(std::sqrt(x * x + y * y + z * z), a[0] * b[0] + a[1] * b[1] + a[2] * b[2]);
}

double inverse_depth_std(double baseline, double focal, double sigma) {
  return std::sqrt(2.0) * sigma / (focal * baseline);
}

double depth_std(double depth, double baseline, double focal, double sigma) {
  return depth * depth * inverse_depth_std(baseline, focal, sigma);
}

std::pair<double, double> depth_interval(double rho, double std_dev, double k) {
  const double near = rho + k * std_dev, far = rho - k * std_dev;
  return {near > 0.0 ? 1.0 / near : kInfinity, far > 0.0 ? 1.0 / far : kInfinity};
}

std::optional<double> inverse_depth(const Pose3& second_from_first, const Point& p,
                                    const Point& q) {
  const Vec3 v = core::rotate(second_from_first.r, {p.x, p.y, 1.0});
  const Vec3& t = second_from_first.t;
  const double ax = q.x * t[2] - t[0], ay = q.y * t[2] - t[1];
  const double norm = ax * ax + ay * ay;
  if (norm == 0.0) return std::nullopt;
  return (ax * (v[0] - q.x * v[2]) + ay * (v[1] - q.y * v[2])) / norm;
}

bool in_front_of_both(const Pose3& second_from_first, const Point& p, const Point& q) {
  const auto rho = inverse_depth(second_from_first, p, q);
  if (!rho || !(*rho > 0.0)) return false;
  // The point is (p, 1) / rho, so rho times its depth in the second camera is this.
  const double turned = core::rotate(second_from_first.r, {p.x, p.y, 1.0})[2];
  return turned + *rho * second_from_first.t[2] > 0.0;
}

}  // namespace slam::visual_geometry
