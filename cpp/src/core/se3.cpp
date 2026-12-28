#include "slam/core/se3.hpp"

#include <cmath>

#include "slam/core/libm.hpp"

namespace slam::core {
namespace {

// Below this squared angle the coefficients that divide a canceled difference by a power
// of the angle use their Taylor series instead.
constexpr double kSeriesBelow = 1e-2;

// The two highest coefficients of the SE(3) Jacobian lose more digits, so their series is
// longer and is used up to an angle of 1 rad: 1/4!, 1/6!, ... and (k-1)/(2k+1)!, k = 2, 3, ...
constexpr std::array<double, 7> kFourth{
    1.0 / 24,        1.0 / 720,         1.0 / 40320,         1.0 / 3628800,
    1.0 / 479001600, 1.0 / 87178291200, 1.0 / 20922789888000};
constexpr std::array<double, 7> kFifth{
    1.0 / 120,        1.0 / 2520,         1.0 / 120960,        1.0 / 9979200,
    1.0 / 1245404160, 1.0 / 217945728000, 1.0 / 50812489728000};

constexpr double kDegree = kPi / 180.0;

double sinc(double x) { return x == 0.0 ? 1.0 : libm_sin(x) / x; }

double norm_sq(const Vec3& v) { return v[0] * v[0] + v[1] * v[1] + v[2] * v[2]; }

// I + first [phi]_x + second [phi]_x^2, the form shared by Exp and both Jacobians.
Rotation polynomial(const Vec3& phi, double first, double second) {
  double x = phi[0], y = phi[1], z = phi[2];
  double xx = x * x, yy = y * y, zz = z * z;
  double xy = second * (x * y), xz = second * (x * z), yz = second * (y * z);
  return {1.0 - second * (yy + zz), xy - first * z, xz + first * y,
          xy + first * z, 1.0 - second * (xx + zz), yz - first * x,
          xz - first * y, yz + first * x, 1.0 - second * (xx + yy)};
}

// (theta - sin theta) / theta^3.
double third(double sq, double theta) {
  if (sq < kSeriesBelow) {
    return 1.0 / 6.0 - sq * (1.0 / 120.0 - sq * (1.0 / 5040.0 - sq / 362880.0));
  }
  return (theta - libm_sin(theta)) / (sq * theta);
}

// [[D, C], [0, D]], the form of every 6x6 matrix acting on (rho, phi).
Matrix blocks(const Rotation& diagonal, const Rotation& corner) {
  Matrix out = zeros(6, 6);
  for (size_t r = 0; r < 3; ++r) {
    for (size_t c = 0; c < 3; ++c) {
      out[r][c] = out[r + 3][c + 3] = diagonal[3 * r + c];
      out[r][c + 3] = corner[3 * r + c];
    }
  }
  return out;
}

// c0 - c1 sq + c2 sq^2 - ...
double alternating(double sq, const std::array<double, 7>& coefficients) {
  double total = 0.0;
  for (size_t k = coefficients.size(); k-- > 0;) total = coefficients[k] - sq * total;
  return total;
}

// The upper right block of the SE(3) left Jacobian (Barfoot, State Estimation for
// Robotics; eq. 180 of Solà et al.).
Rotation coupling(const Vec3& rho, const Vec3& phi) {
  double sq = norm_sq(phi);
  double theta = std::sqrt(sq);
  double c3 = third(sq, theta);
  double c4, c5;
  if (sq < 1.0) {
    c4 = alternating(sq, kFourth);
    c5 = alternating(sq, kFifth);
  } else {
    double cosine = libm_cos(theta);
    c4 = (sq + 2.0 * cosine - 2.0) / (2.0 * sq * sq);
    c5 = (2.0 * theta - 3.0 * libm_sin(theta) + theta * cosine) / (2.0 * sq * sq * theta);
  }
  Rotation p = skew(rho), f = skew(phi);
  Rotation fp = multiply(f, p), pf = multiply(p, f);
  Rotation fpf = multiply(fp, f);
  Rotation ffp = multiply(f, fp), pff = multiply(pf, f);
  Rotation fpff = multiply(fpf, f), ffpf = multiply(f, fpf);
  Rotation out;
  for (size_t k = 0; k < 9; ++k) {
    out[k] = 0.5 * p[k] + c3 * (fp[k] + pf[k] + fpf[k]) +
             c4 * (ffp[k] + pff[k] - 3.0 * fpf[k]) + c5 * (fpff[k] + ffpf[k]);
  }
  return out;
}

}  // namespace

Rotation multiply(const Rotation& a, const Rotation& b) {
  Rotation out;
  for (size_t i = 0; i < 3; ++i) {
    for (size_t j = 0; j < 3; ++j) {
      out[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
    }
  }
  return out;
}

Rotation transpose(const Rotation& r) {
  return {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]};
}

Vec3 rotate(const Rotation& r, const Vec3& v) {
  return {r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
          r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
          r[6] * v[0] + r[7] * v[1] + r[8] * v[2]};
}

Pose3 compose(const Pose3& a, const Pose3& b) { return {multiply(a.r, b.r), act(a, b.t)}; }

Pose3 inverse(const Pose3& a) {
  Rotation r = transpose(a.r);
  Vec3 t = rotate(r, a.t);
  return {r, {-t[0], -t[1], -t[2]}};
}

Vec3 act(const Pose3& a, const Vec3& p) {
  Vec3 q = rotate(a.r, p);
  return {q[0] + a.t[0], q[1] + a.t[1], q[2] + a.t[2]};
}

Vec3 act_inverse(const Pose3& a, const Vec3& p) {
  return rotate(transpose(a.r), {p[0] - a.t[0], p[1] - a.t[1], p[2] - a.t[2]});
}

Rotation from_rpy(double roll, double pitch, double yaw) {
  double cr = libm_cos(roll), sr = libm_sin(roll);
  double cp = libm_cos(pitch), sp = libm_sin(pitch);
  double cy = libm_cos(yaw), sy = libm_sin(yaw);
  return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
          sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
          -sp, cp * sr, cp * cr};
}

Vec3 body_rate(double roll, double pitch, const Vec3& rates) {
  double cr = libm_cos(roll), sr = libm_sin(roll);
  double cp = libm_cos(pitch), sp = libm_sin(pitch);
  double d_roll = rates[0], d_pitch = rates[1], d_yaw = rates[2];
  return {d_roll - d_yaw * sp, d_pitch * cr + d_yaw * cp * sr, -d_pitch * sr + d_yaw * cp * cr};
}

Pose3 from_degrees(const Vec6& v) {
  return {from_rpy(v[3] * kDegree, v[4] * kDegree, v[5] * kDegree), {v[0], v[1], v[2]}};
}

Pose3 lift(const Pose& p) {
  double c = libm_cos(p.theta);
  double s = libm_sin(p.theta);
  return {{c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0}, {p.x, p.y, 0.0}};
}

Pose planar_pose(const Pose3& a) { return {a.t[0], a.t[1], std::atan2(a.r[3], a.r[0])}; }

Quaternion to_quaternion(const Rotation& r) {
  double trace = r[0] + r[4] + r[8];
  Quaternion q;
  if (trace > 0.0) {
    double s = 2.0 * std::sqrt(trace + 1.0);
    q = {(r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s, 0.25 * s};
  } else if (r[0] >= r[4] && r[0] >= r[8]) {
    double s = 2.0 * std::sqrt(1.0 + r[0] - r[4] - r[8]);
    q = {0.25 * s, (r[1] + r[3]) / s, (r[2] + r[6]) / s, (r[7] - r[5]) / s};
  } else if (r[4] >= r[8]) {
    double s = 2.0 * std::sqrt(1.0 + r[4] - r[0] - r[8]);
    q = {(r[1] + r[3]) / s, 0.25 * s, (r[5] + r[7]) / s, (r[2] - r[6]) / s};
  } else {
    double s = 2.0 * std::sqrt(1.0 + r[8] - r[0] - r[4]);
    q = {(r[2] + r[6]) / s, (r[5] + r[7]) / s, 0.25 * s, (r[3] - r[1]) / s};
  }
  if (q[3] >= 0.0) return q;
  return {-q[0], -q[1], -q[2], -q[3]};
}

Rotation from_quaternion(const Quaternion& q) {
  double x = q[0], y = q[1], z = q[2], w = q[3];
  return {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
          2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
          2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)};
}

// Rodrigues' formula; (1 - cos)/theta^2 in half-angle form avoids cancellation.
Rotation so3_exp(const Vec3& phi) {
  double theta = std::sqrt(norm_sq(phi));
  double half = sinc(0.5 * theta);
  return polynomial(phi, sinc(theta), 0.5 * (half * half));
}

// Through the quaternion, so it stays accurate near 0 and near pi, where the trace formula
// does not.
Vec3 so3_log(const Rotation& r) {
  Quaternion q = to_quaternion(r);
  double n = std::sqrt(norm_sq({q[0], q[1], q[2]}));
  double k = n == 0.0 ? 2.0 : 2.0 * std::atan2(n, q[3]) / n;
  return {k * q[0], k * q[1], k * q[2]};
}

Rotation skew(const Vec3& v) { return {0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0}; }

Rotation so3_left_jacobian(const Vec3& phi) {
  double sq = norm_sq(phi);
  double theta = std::sqrt(sq);
  double half = sinc(0.5 * theta);
  return polynomial(phi, 0.5 * (half * half), third(sq, theta));
}

Rotation so3_left_jacobian_inverse(const Vec3& phi) {
  double sq = norm_sq(phi);
  double d;
  if (sq < kSeriesBelow) {
    d = 1.0 / 12.0 + sq * (1.0 / 720.0 + sq * (1.0 / 30240.0 + sq / 1209600.0));
  } else {
    double half = 0.5 * std::sqrt(sq);
    d = (1.0 - half * libm_cos(half) / libm_sin(half)) / sq;
  }
  return polynomial(phi, -0.5, d);
}

// R = Exp(phi), t = V(phi) rho with V the left Jacobian of SO(3).
Pose3 se3_exp(const Vec3& rho, const Vec3& phi) {
  return {so3_exp(phi), rotate(so3_left_jacobian(phi), rho)};
}

std::pair<Vec3, Vec3> se3_log(const Pose3& a) {
  Vec3 phi = so3_log(a.r);
  return {rotate(so3_left_jacobian_inverse(phi), a.t), phi};
}

Pose3 interpolate(const Pose3& a, const Pose3& b, double s) {
  auto [rho, phi] = se3_log(compose(inverse(a), b));
  return compose(a, se3_exp({s * rho[0], s * rho[1], s * rho[2]},
                            {s * phi[0], s * phi[1], s * phi[2]}));
}

Matrix adjoint(const Pose3& a) { return blocks(a.r, multiply(skew(a.t), a.r)); }

Matrix se3_left_jacobian(const Vec3& rho, const Vec3& phi) {
  return blocks(so3_left_jacobian(phi), coupling(rho, phi));
}

Matrix se3_left_jacobian_inverse(const Vec3& rho, const Vec3& phi) {
  Rotation inv = so3_left_jacobian_inverse(phi);
  Rotation corner = multiply(multiply(inv, coupling(rho, phi)), inv);
  for (double& x : corner) x = -x;
  return blocks(inv, corner);
}

}  // namespace slam::core
