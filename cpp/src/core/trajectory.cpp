#include "slam/core/trajectory.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/geometry.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {
namespace {

// The time a whole number of ticks may exceed the spline by through rounding, in ticks.
constexpr double kRounding = 1e-9;

// Weights of c0, c2 and c3. That of c1 is one minus their sum.
Vec3 basis(double u) {
  double v = 1.0 - u;
  return {v * v * v / 6.0, (((-3.0 * u + 3.0) * u + 3.0) * u + 1.0) / 6.0, u * u * u / 6.0};
}

Vec3 basis_rate(double u) {
  double v = 1.0 - u;
  return {-0.5 * (v * v), (-1.5 * u + 1.0) * u + 0.5, 0.5 * (u * u)};
}

Vec3 basis_curvature(double u) { return {1.0 - u, 1.0 - 3.0 * u, u}; }

}  // namespace

Spline::Spline(const SplineConfig& config)
    : tick_(config.tick), knot_(config.knot), control_(config.control) {
  for (Vec6& c : control_) {
    for (size_t k = 3; k < 6; ++k) c[k] = c[k] * (kPi / 180.0);
  }
  duration_ = static_cast<double>(control_.size() - 3) * knot_;
  steps_ = static_cast<int>(std::floor(duration_ / tick_ + kRounding)) + 1;
}

Pose3 Spline::pose(double time) const {
  Vec6 c = blend(time, basis, true);
  return {from_rpy(c[3], c[4], c[5]), {c[0], c[1], c[2]}};
}

Pose Spline::planar_pose(double time) const {
  Vec6 c = blend(time, basis, true);
  return {c[0], c[1], wrap(c[5])};
}

MotionState Spline::state(double time) const {
  Vec6 c = blend(time, basis, true);
  Vec6 rate = blend(time, basis_rate, false);
  for (double& value : rate) value = value / knot_;
  Vec6 curvature = blend(time, basis_curvature, false);
  double square = knot_ * knot_;
  for (double& value : curvature) value = value / square;
  return {{from_rpy(c[3], c[4], c[5]), {c[0], c[1], c[2]}},
          {rate[0], rate[1], rate[2]},
          {curvature[0], curvature[1], curvature[2]},
          body_rate(c[3], c[4], {rate[3], rate[4], rate[5]})};
}

Vec6 Spline::blend(double time, Basis weights, bool about) const {
  double s = time / knot_;
  int i = std::min(static_cast<int>(std::floor(s)), static_cast<int>(control_.size()) - 4);
  Vec3 w = weights(s - static_cast<double>(i));
  const Vec6* c = &control_[static_cast<size_t>(i)];
  Vec6 out;
  for (size_t k = 0; k < 6; ++k) {
    double offset = w[0] * (c[0][k] - c[1][k]) + w[1] * (c[2][k] - c[1][k]) +
                    w[2] * (c[3][k] - c[1][k]);
    out[k] = about ? c[1][k] + offset : offset;
  }
  return out;
}

}  // namespace slam::core
