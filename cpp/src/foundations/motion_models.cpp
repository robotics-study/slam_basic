#include "slam/foundations/motion_models.hpp"

#include <cmath>
#include <limits>
#include <utility>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/linalg.hpp"

namespace slam::foundations {

using core::kPi;
using core::libm_cos;
using core::libm_sin;
using core::Matrix;
using core::Pose;
using core::Twist;

namespace {

// Half turn angle below which the derivative of sin(a)/a is taken from its series. The
// closed form subtracts two numbers near 1 there.
constexpr double kSmallAngle = 1e-3;
constexpr double kHalfPi = 0.5 * kPi;

double normal(double e, double variance) {
  return std::exp(-0.5 * e * e / variance) / std::sqrt(2.0 * kPi * variance);
}

double sinc(double a) { return a != 0.0 ? libm_sin(a) / a : 1.0; }

double sinc_rate(double a) {
  if (std::abs(a) < kSmallAngle) return a * (a * a / 30.0 - 1.0 / 3.0);
  return (libm_cos(a) - libm_sin(a) / a) / a;
}

Matrix mapped(const Matrix& jacobian, const std::array<double, 3>& variances) {
  Matrix m = core::zeros(3, 3);
  for (int i = 0; i < 3; ++i) m[i][i] = variances[i];
  return core::congruence(jacobian, m);
}

}  // namespace

std::array<double, 3> velocity_variances(const Velocity& u, const VelocityNoise& alpha) {
  const double v2 = u.v * u.v, w2 = u.w * u.w;
  return {alpha[0] * v2 + alpha[1] * w2, alpha[2] * v2 + alpha[3] * w2,
          alpha[4] * v2 + alpha[5] * w2};
}

Twist velocity_motion(const Velocity& u, double g) {
  const double a = 0.5 * u.w * u.dt;
  const double chord = u.v * u.dt * sinc(a);
  return {chord * libm_cos(a), chord * libm_sin(a), u.w * u.dt + g * u.dt};
}

Matrix velocity_jacobian(const Velocity& u) {
  const double a = 0.5 * u.w * u.dt;
  const double c = libm_cos(a), s = libm_sin(a);
  const double k = sinc(a), rate = sinc_rate(a);
  const double half = 0.5 * u.v * u.dt * u.dt;
  return {
      {u.dt * k * c, half * (rate * c - k * s), 0.0},
      {u.dt * k * s, half * (rate * s + k * c), 0.0},
      {0.0, u.dt, u.dt},
  };
}

Matrix velocity_covariance(const Velocity& u, const VelocityNoise& alpha) {
  return mapped(velocity_jacobian(u), velocity_variances(u, alpha));
}

Pose sample_velocity(const Pose& pose, const Velocity& u, const VelocityNoise& alpha,
                     core::Rng& rng) {
  const auto [var_v, var_w, var_g] = velocity_variances(u, alpha);
  const double v = u.v + rng.gaussian(0.0, std::sqrt(var_v));
  const double w = u.w + rng.gaussian(0.0, std::sqrt(var_w));
  const double g = rng.gaussian(0.0, std::sqrt(var_g));
  return core::pose_compose(pose, velocity_motion({v, w, u.dt}, g));
}

double velocity_density(const Pose& after, const Pose& pose, const Velocity& u,
                        const VelocityNoise& alpha) {
  const Twist m = core::pose_minus(pose, after);
  double distance = std::sqrt(m.dx * m.dx + m.dy * m.dy);
  if (distance == 0.0) return std::numeric_limits<double>::infinity();
  double a = std::atan2(m.dy, m.dx);
  // A chord that points backwards belongs to an arc driven in reverse.
  if (a > kHalfPi) {
    a -= kPi;
    distance = -distance;
  } else if (a <= -kHalfPi) {
    a += kPi;
    distance = -distance;
  }
  const double k = sinc(a);
  const double v = distance / (u.dt * k);
  const double w = 2.0 * a / u.dt;
  const double g = core::wrap(m.dtheta - 2.0 * a) / u.dt;
  const auto [var_v, var_w, var_g] = velocity_variances(u, alpha);
  const double noise = normal(v - u.v, var_v) * normal(w - u.w, var_w) * normal(g, var_g);
  return noise * 2.0 / (std::abs(distance) * k * u.dt * u.dt * u.dt);
}

Turns decompose(const Twist& m) {
  double trans = std::sqrt(m.dx * m.dx + m.dy * m.dy);
  double rot1 = trans > 0.0 ? std::atan2(m.dy, m.dx) : 0.0;
  if (rot1 > kHalfPi) {
    rot1 -= kPi;
    trans = -trans;
  } else if (rot1 <= -kHalfPi) {
    rot1 += kPi;
    trans = -trans;
  }
  return {rot1, trans, core::wrap(m.dtheta - rot1)};
}

Twist turns_motion(const Turns& d) {
  return {d.trans * libm_cos(d.rot1), d.trans * libm_sin(d.rot1), d.rot1 + d.rot2};
}

std::array<double, 3> turns_variances(const Turns& d, const OdometryNoise& alpha) {
  const double r1 = d.rot1 * d.rot1, t = d.trans * d.trans, r2 = d.rot2 * d.rot2;
  return {alpha[0] * r1 + alpha[1] * t, alpha[2] * t + alpha[3] * (r1 + r2),
          alpha[0] * r2 + alpha[1] * t};
}

Matrix turns_jacobian(const Turns& d) {
  const double c = libm_cos(d.rot1), s = libm_sin(d.rot1);
  return {{-d.trans * s, c, 0.0}, {d.trans * c, s, 0.0}, {1.0, 0.0, 1.0}};
}

Matrix odometry_covariance(const Twist& m, const OdometryNoise& alpha) {
  const Turns d = decompose(m);
  return mapped(turns_jacobian(d), turns_variances(d, alpha));
}

Pose sample_odometry(const Pose& pose, const Twist& m, const OdometryNoise& alpha,
                     core::Rng& rng) {
  const Turns d = decompose(m);
  const auto [var_1, var_t, var_2] = turns_variances(d, alpha);
  const double rot1 = d.rot1 + rng.gaussian(0.0, std::sqrt(var_1));
  const double trans = d.trans + rng.gaussian(0.0, std::sqrt(var_t));
  const double rot2 = d.rot2 + rng.gaussian(0.0, std::sqrt(var_2));
  return core::pose_compose(pose, turns_motion({rot1, trans, rot2}));
}

double odometry_density(const Pose& after, const Pose& pose, const Twist& m,
                        const OdometryNoise& alpha) {
  const Turns d = decompose(m);
  const Turns e = decompose(core::pose_minus(pose, after));
  if (e.trans == 0.0) return std::numeric_limits<double>::infinity();
  const auto [var_1, var_t, var_2] = turns_variances(d, alpha);
  double total = 0.0;
  // Driving forwards after a half turn reaches the same pose as driving in reverse.
  for (const auto& [turn, sign] : {std::pair{0.0, 1.0}, std::pair{kPi, -1.0}}) {
    total += normal(core::wrap(e.rot1 + turn - d.rot1), var_1) *
             normal(sign * e.trans - d.trans, var_t) *
             normal(core::wrap(e.rot2 - turn - d.rot2), var_2);
  }
  return total / std::abs(e.trans);
}

Twist wheel_motion(double left, double right, double base) {
  return velocity_motion({0.5 * (left + right), (right - left) / base, 1.0});
}

std::vector<Pose> square_path(const Wheels& actual, const Wheels& believed, double side,
                              bool clockwise) {
  const double turn = (clockwise ? -kHalfPi : kHalfPi) * 0.5 * believed.base;
  const double slip_left = actual.left / believed.left;
  const double slip_right = actual.right / believed.right;
  std::vector<Pose> poses{Pose{0.0, 0.0, 0.0}};
  const auto roll = [&](double left, double right) {
    poses.push_back(core::pose_compose(
        poses.back(), wheel_motion(left * slip_left, right * slip_right, actual.base)));
  };
  for (int k = 0; k < 4; ++k) {
    roll(side, side);
    roll(-turn, turn);
  }
  return poses;
}

Wheels calibrate(const Wheels& believed, double side, const core::Point& cw,
                 const core::Point& ccw) {
  // Rotation missing per turn, and rotation gained per side, averaged over both axes.
  const double alpha = -(cw.x + ccw.x + cw.y - ccw.y) / (8.0 * side);
  const double beta = -(cw.x - ccw.x + cw.y + ccw.y) / (8.0 * side);
  const double base = believed.base * kHalfPi / (kHalfPi - alpha);
  // A side of length s on an arc that turns by beta has radius s / beta.
  const double lean = 0.5 * beta * base / side;
  const double ratio = (1.0 + lean) / (1.0 - lean) * believed.right / believed.left;
  const double mean = 0.5 * (believed.left + believed.right);
  const double left = mean * 2.0 / (ratio + 1.0);
  return {left, ratio * left, base};
}

}  // namespace slam::foundations
