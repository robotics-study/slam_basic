#include "slam/core/preintegration.hpp"

#include <algorithm>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {
namespace {

void set_block(Matrix& out, size_t row, size_t column, double sign, const Rotation& block) {
  for (size_t r = 0; r < 3; ++r) {
    for (size_t c = 0; c < 3; ++c) out[row + r][column + c] = sign * block[3 * r + c];
  }
}

Vector retract(const Vector& value, const Vector& delta) {
  Vector out = value;
  const Rotation turned =
      multiply(to_inertial(value).first.r, so3_exp({delta[0], delta[1], delta[2]}));
  std::copy(turned.begin(), turned.end(), out.begin());
  for (size_t k = 0; k < 12; ++k) out[9 + k] = value[9 + k] + delta[3 + k];
  return out;
}

}  // namespace

Preintegrated preintegrate(const std::vector<ImuSample>& samples, const ImuBias& bias,
                           const ImuNoise& noise) {
  NavState increment;
  Matrix cov = zeros(15, 15);
  // The columns of the transition matrix that belong to the biases.
  Matrix phi = zeros(15, 6);
  for (size_t i = 0; i < 6; ++i) phi[9 + i][i] = 1.0;
  for (size_t k = 0; k + 1 < samples.size(); ++k) {
    const double dt = samples[k + 1].stamp - samples[k].stamp;
    const Motion motion = unbiased_mean(samples[k], samples[k + 1], bias);
    const Transition step = linearize(increment.r, motion, dt);
    cov = propagate_covariance(step, cov, noise);
    phi = apply_transition(step, phi);
    increment = advance(increment, motion, Vec3{}, dt);
  }
  phi.resize(9);
  return {samples.back().stamp - samples.front().stamp, bias, increment, phi, cov};
}

Vector bias_offset(const Preintegrated& pre, const ImuBias& bias) {
  double d[6];
  for (size_t i = 0; i < 3; ++i) {
    d[i] = bias.gyro[i] - pre.bias.gyro[i];
    d[3 + i] = bias.accel[i] - pre.bias.accel[i];
  }
  Vector out;
  for (const Vector& row : pre.by_bias) {
    double s = 0.0;
    for (size_t k = 0; k < 6; ++k) s += row[k] * d[k];
    out.push_back(s);
  }
  return out;
}

NavState corrected(const Preintegrated& pre, const ImuBias& bias) {
  const Vector c = bias_offset(pre, bias);
  NavState out;
  out.r = multiply(pre.increment.r, so3_exp({c[0], c[1], c[2]}));
  for (size_t i = 0; i < 3; ++i) {
    out.p[i] = pre.increment.p[i] + c[3 + i];
    out.v[i] = pre.increment.v[i] + c[6 + i];
  }
  return out;
}

NavState predict(const NavState& start, const Preintegrated& pre, const ImuBias& bias,
                 const Vec3& gravity) {
  const NavState d = corrected(pre, bias);
  const double dt = pre.dt;
  const Vec3 dp = rotate(start.r, d.p), dv = rotate(start.r, d.v);
  const double half = 0.5 * dt * dt;
  NavState out;
  out.r = multiply(start.r, d.r);
  for (size_t i = 0; i < 3; ++i) {
    out.p[i] = start.p[i] + dt * start.v[i] + half * gravity[i] + dp[i];
    out.v[i] = start.v[i] + dt * gravity[i] + dv[i];
  }
  return out;
}

Evaluation imu_factor(const Preintegrated& pre, const NavState& si, const ImuBias& bi,
                      const NavState& sj, const ImuBias& bj, const Vec3& gravity) {
  const double dt = pre.dt;
  const double half = 0.5 * dt * dt;
  const NavState d = corrected(pre, bi);
  const Rotation back = transpose(si.r);
  Vec3 moved{}, sped{};
  for (size_t i = 0; i < 3; ++i) {
    sped[i] = sj.v[i] - si.v[i] - dt * gravity[i];
    moved[i] = sj.p[i] - si.p[i] - dt * si.v[i] - half * gravity[i];
  }
  const Vec3 dv = rotate(back, sped), dp = rotate(back, moved);
  const Rotation relative = multiply(back, sj.r);
  const Vec3 turn = so3_log(multiply(transpose(d.r), relative));
  Vector error(15);
  for (size_t i = 0; i < 3; ++i) {
    error[i] = turn[i];
    error[3 + i] = dp[i] - d.p[i];
    error[6 + i] = dv[i] - d.v[i];
    error[9 + i] = bj.gyro[i] - bi.gyro[i];
    error[12 + i] = bj.accel[i] - bi.accel[i];
  }
  Matrix by_i = zeros(15, 15), by_j = zeros(15, 15);
  const Rotation right_inverse = so3_left_jacobian_inverse({-turn[0], -turn[1], -turn[2]});
  set_block(by_i, 0, 0, -1.0, multiply(right_inverse, transpose(relative)));
  set_block(by_j, 0, 0, 1.0, right_inverse);
  set_block(by_i, 3, 0, 1.0, skew(dp));
  set_block(by_i, 3, 3, -1.0, back);
  set_block(by_i, 3, 6, -dt, back);
  set_block(by_j, 3, 3, 1.0, back);
  set_block(by_i, 6, 0, 1.0, skew(dv));
  set_block(by_i, 6, 6, -1.0, back);
  set_block(by_j, 6, 6, 1.0, back);
  // The correction c turns dR by Exp(c), and Log(Exp(c + e)^-1 X) moves by
  // -Jr^-1(turn) X^T Jr(c) e with X the rest of the product.
  const Vector c = bias_offset(pre, bi);
  const Rotation chain = multiply(multiply(right_inverse, transpose(so3_exp(turn))),
                                  so3_left_jacobian({-c[0], -c[1], -c[2]}));
  for (size_t column = 0; column < 6; ++column) {
    for (size_t r = 0; r < 3; ++r) {
      double s = 0.0;
      for (size_t k = 0; k < 3; ++k) s += chain[3 * r + k] * pre.by_bias[k][column];
      by_i[r][9 + column] = -s;
    }
    for (size_t r = 3; r < 9; ++r) by_i[r][9 + column] = -pre.by_bias[r][column];
  }
  for (size_t k = 9; k < 15; ++k) {
    by_i[k][k] = -1.0;
    by_j[k][k] = 1.0;
  }
  return {error, {by_i, by_j}};
}

Vector inertial_value(const NavState& nav, const ImuBias& bias) {
  Vector out(nav.r.begin(), nav.r.end());
  for (const Vec3& part : {nav.p, nav.v, bias.gyro, bias.accel}) {
    out.insert(out.end(), part.begin(), part.end());
  }
  return out;
}

std::pair<NavState, ImuBias> to_inertial(const Vector& x) {
  NavState nav;
  std::copy(x.begin(), x.begin() + 9, nav.r.begin());
  std::copy(x.begin() + 9, x.begin() + 12, nav.p.begin());
  std::copy(x.begin() + 12, x.begin() + 15, nav.v.begin());
  return {nav, {{x[15], x[16], x[17]}, {x[18], x[19], x[20]}}};
}

Variable inertial_variable(const NavState& nav, const ImuBias& bias, bool fixed) {
  return {inertial_value(nav, bias), 15, retract, fixed};
}

Residual imu_residual(int i, int j, const Preintegrated& pre, const Vec3& gravity) {
  return {{i, j}, spd_inverse(pre.cov), [pre, gravity](const std::vector<Vector>& x) {
            const auto [si, bi] = to_inertial(x[0]);
            const auto [sj, bj] = to_inertial(x[1]);
            return imu_factor(pre, si, bi, sj, bj, gravity);
          }};
}

}  // namespace slam::core
