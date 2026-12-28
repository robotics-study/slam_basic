#include "slam/foundations/lie_groups.hpp"

#include <array>
#include <cmath>
#include <limits>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::foundations {

using core::Matrix;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

// Position of (x, y, heading) in the tangent vector (rho, phi).
constexpr std::array<size_t, 3> kPlanar{0, 1, 5};

}  // namespace

Rotation euler_interpolation(const Vec3& start, const Vec3& end, double s) {
  return core::from_rpy(start[0] + s * (end[0] - start[0]), start[1] + s * (end[1] - start[1]),
                        start[2] + s * (end[2] - start[2]));
}

Rotation geodesic(const Rotation& a, const Rotation& b, double s) {
  const Vec3 phi = core::so3_log(core::multiply(core::transpose(a), b));
  return core::multiply(a, core::so3_exp({s * phi[0], s * phi[1], s * phi[2]}));
}

double angle_between(const Rotation& a, const Rotation& b) {
  const Vec3 v = core::so3_log(core::multiply(core::transpose(a), b));
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

Pose3 perturb(const Pose3& mean, const Vector& xi) {
  return core::compose(mean, core::se3_exp({xi[0], xi[1], xi[2]}, {xi[3], xi[4], xi[5]}));
}

Vector error(const Pose3& mean, const Pose3& pose) {
  const auto [rho, phi] = core::se3_log(core::compose(core::inverse(mean), pose));
  return {rho[0], rho[1], rho[2], phi[0], phi[1], phi[2]};
}

Matrix world_covariance(const UncertainPose& a) {
  return core::congruence(core::adjoint(a.mean), a.covariance);
}

UncertainPose inverted(const UncertainPose& a) {
  return {core::inverse(a.mean), world_covariance(a)};
}

UncertainPose compound(const UncertainPose& a, const UncertainPose& b) {
  Matrix total = core::congruence(core::adjoint(core::inverse(b.mean)), a.covariance);
  for (size_t r = 0; r < total.size(); ++r) {
    for (size_t c = 0; c < total.size(); ++c) total[r][c] += b.covariance[r][c];
  }
  return {core::compose(a.mean, b.mean), total};
}

std::vector<UncertainPose> repeat(const Pose3& start, const UncertainPose& step, int count) {
  std::vector<UncertainPose> out{{start, core::zeros(6, 6)}};
  for (int k = 0; k < count; ++k) out.push_back(compound(out.back(), step));
  return out;
}

Matrix planar(const Matrix& m) {
  Matrix out;
  for (size_t r : kPlanar) {
    Vector row;
    for (size_t c : kPlanar) row.push_back(m[r][c]);
    out.push_back(row);
  }
  return out;
}

double squared_distance(const Vector& e, const Matrix& covariance) {
  const auto low = core::cholesky(covariance);
  if (!low) return std::numeric_limits<double>::infinity();
  double total = 0.0;
  for (double y : core::solve_lower(*low, e)) total += y * y;
  return total;
}

}  // namespace slam::foundations
