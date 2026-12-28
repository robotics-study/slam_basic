#include "slam/core/strapdown.hpp"

#include <cmath>

#include "slam/core/linalg.hpp"

namespace slam::core {
namespace {

Rotation scaled(double k, const Rotation& m) {
  Rotation out;
  for (size_t i = 0; i < 9; ++i) out[i] = k * m[i];
  return out;
}

Vec3 mean(const Vec3& x, const Vec3& y, const Vec3& offset) {
  return {0.5 * (x[0] + y[0]) - offset[0], 0.5 * (x[1] + y[1]) - offset[1],
          0.5 * (x[2] + y[2]) - offset[2]};
}

}  // namespace

Motion unbiased_mean(const ImuSample& a, const ImuSample& b, const ImuBias& bias) {
  return {mean(a.gyro, b.gyro, bias.gyro), mean(a.accel, b.accel, bias.accel)};
}

NavState advance(const NavState& state, const Motion& motion, const Vec3& gravity, double dt) {
  const Vec3& rate = motion.rate;
  const double half = 0.5 * dt;
  const Rotation middle =
      multiply(state.r, so3_exp({half * rate[0], half * rate[1], half * rate[2]}));
  const Vec3 f = rotate(middle, motion.force);
  const Vec3 a{f[0] + gravity[0], f[1] + gravity[1], f[2] + gravity[2]};
  NavState out;
  out.r = multiply(state.r, so3_exp({dt * rate[0], dt * rate[1], dt * rate[2]}));
  for (size_t i = 0; i < 3; ++i) {
    out.p[i] = state.p[i] + dt * state.v[i] + half * dt * a[i];
    out.v[i] = state.v[i] + dt * a[i];
  }
  return out;
}

Transition linearize(const Rotation& r, const Motion& motion, double dt) {
  const Vec3& rate = motion.rate;
  const double half = 0.5 * dt;
  const Vec3 to_middle{half * rate[0], half * rate[1], half * rate[2]};
  const Vec3 turn{-dt * rate[0], -dt * rate[1], -dt * rate[2]};
  // Jr(x) = Jl(-x)
  const Rotation right_half = so3_left_jacobian({-to_middle[0], -to_middle[1], -to_middle[2]});
  const Rotation in_start = so3_exp(to_middle);
  const Rotation middle = multiply(r, in_start);
  // Raising the gyroscope bias turns the middle of the interval back, hence force_gyro.
  return {dt,
          so3_exp(turn),
          scaled(-dt, so3_left_jacobian(turn)),
          scaled(-dt, multiply(r, skew(rotate(in_start, motion.force)))),
          scaled(half * dt, multiply(multiply(middle, skew(motion.force)), right_half)),
          scaled(-dt, middle)};
}

Matrix apply_transition(const Transition& step, const Matrix& m) {
  const size_t n = m.size(), columns = m[0].size();
  Matrix out = m;
  const double dt = step.dt, half = 0.5 * step.dt;
  for (size_t i = 0; i < 3; ++i) {
    const size_t a = 3 * i, b = 3 * i + 1, c = 3 * i + 2;
    for (size_t k = 0; k < columns; ++k) {
      const double x0 = m[0][k], x1 = m[1][k], x2 = m[2][k];
      const double g0 = m[9][k], g1 = m[10][k], g2 = m[11][k];
      double dv = step.force_turn[a] * x0 + step.force_turn[b] * x1 + step.force_turn[c] * x2 +
                  step.force_gyro[a] * g0 + step.force_gyro[b] * g1 + step.force_gyro[c] * g2 +
                  step.force_accel[a] * m[12][k] + step.force_accel[b] * m[13][k] +
                  step.force_accel[c] * m[14][k];
      if (n == 18) dv += dt * m[15 + i][k];
      out[i][k] = step.turn[a] * x0 + step.turn[b] * x1 + step.turn[c] * x2 +
                  step.turn_bias[a] * g0 + step.turn_bias[b] * g1 + step.turn_bias[c] * g2;
      out[3 + i][k] = m[3 + i][k] + dt * m[6 + i][k] + half * dv;
      out[6 + i][k] = m[6 + i][k] + dv;
    }
  }
  return out;
}

Matrix propagate_covariance(const Transition& step, const Matrix& p, const ImuNoise& noise) {
  const size_t n = p.size();
  Matrix full = apply_transition(step, transposed(apply_transition(step, p)));  // F (F P)^T
  const double dt = step.dt;
  const double accel = noise.accel * noise.accel * dt;
  const double q[5] = {noise.gyro * noise.gyro * dt, 0.25 * dt * dt * accel, accel,
                       noise.gyro_walk * noise.gyro_walk * dt,
                       noise.accel_walk * noise.accel_walk * dt};
  for (size_t i = 0; i < 15; ++i) full[i][i] += q[i / 3];
  for (size_t i = 0; i < 3; ++i) full[3 + i][6 + i] += 0.5 * dt * accel;
  for (size_t r = 0; r < n; ++r) {
    for (size_t c = 0; c < r; ++c) full[r][c] = full[c][r];
  }
  return full;
}

Alignment align_at_rest(const std::vector<ImuSample>& samples, double gravity, double yaw) {
  const double n = static_cast<double>(samples.size());
  Vec3 gyro{}, force{};
  for (const ImuSample& s : samples) {
    for (size_t i = 0; i < 3; ++i) {
      gyro[i] += s.gyro[i];
      force[i] += s.accel[i];
    }
  }
  const double x = force[0] / n, y = force[1] / n, z = force[2] / n;
  const double norm = std::sqrt(x * x + y * y + z * z);
  const double excess = (norm - gravity) / norm;
  return {from_rpy(std::atan2(y, z), std::atan2(-x, std::sqrt(y * y + z * z)), yaw),
          {{gyro[0] / n, gyro[1] / n, gyro[2] / n}, {excess * x, excess * y, excess * z}}};
}

}  // namespace slam::core
