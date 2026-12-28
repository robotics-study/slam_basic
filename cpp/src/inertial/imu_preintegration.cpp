#include "slam/inertial/imu_preintegration.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/se3.hpp"

namespace slam::inertial {

using core::ImuBias;
using core::ImuNoise;
using core::ImuSample;
using core::Matrix;
using core::NavState;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

double norm(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

Vec3 minus3(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

}  // namespace

Difference difference(const NavState& a, const NavState& b) {
  return {norm(core::so3_log(core::multiply(core::transpose(a.r), b.r))), norm(minus3(a.p, b.p)),
          norm(minus3(a.v, b.v))};
}

Correction correction_error(const std::vector<ImuSample>& samples, const core::Preintegrated& pre,
                            const ImuBias& bias, const ImuNoise& noise) {
  const NavState exact = core::preintegrate(samples, bias, noise).increment;
  return {difference(pre.increment, exact), difference(core::corrected(pre, bias), exact)};
}

core::Residual pose_residual(int i, const Pose3& pose, double sigma_theta, double sigma_position) {
  const double angle = 1.0 / (sigma_theta * sigma_theta);
  const double shift = 1.0 / (sigma_position * sigma_position);
  return {{i},
          core::diagonal({angle, angle, angle, shift, shift, shift}),
          [pose](const std::vector<Vector>& x) {
            const NavState nav = core::to_inertial(x[0]).first;
            const Rotation back = core::transpose(pose.r);
            const Vec3 turn = core::so3_log(core::multiply(back, nav.r));
            const Vec3 shifted = core::rotate(back, minus3(nav.p, pose.t));
            Matrix jacobian = core::zeros(6, 15);
            const Rotation inverse =
                core::so3_left_jacobian_inverse({-turn[0], -turn[1], -turn[2]});
            for (size_t r = 0; r < 3; ++r) {
              for (size_t c = 0; c < 3; ++c) {
                jacobian[r][c] = inverse[3 * r + c];
                jacobian[3 + r][3 + c] = back[3 * r + c];
              }
            }
            return core::Evaluation{
                {turn[0], turn[1], turn[2], shifted[0], shifted[1], shifted[2]}, {jacobian}};
          }};
}

Smoothed smooth(const std::vector<std::vector<ImuSample>>& segments,
                const std::vector<Pose3>& poses, double sigma_theta, double sigma_position,
                const ImuNoise& noise, const Vec3& gravity) {
  std::vector<core::Variable> variables;
  std::vector<core::Residual> residuals;
  for (size_t k = 0; k < poses.size(); ++k) {
    const size_t a = std::min(k, poses.size() - 2);
    const double dt = segments[a].back().stamp - segments[a].front().stamp;
    const Vec3 moved = minus3(poses[a + 1].t, poses[a].t);
    const NavState nav{poses[k].r, poses[k].t, {moved[0] / dt, moved[1] / dt, moved[2] / dt}};
    variables.push_back(core::inertial_variable(nav, ImuBias{}));
    residuals.push_back(pose_residual(static_cast<int>(k), poses[k], sigma_theta, sigma_position));
  }
  for (size_t k = 0; k < segments.size(); ++k) {
    const core::Preintegrated pre = core::preintegrate(segments[k], ImuBias{}, noise);
    const int i = static_cast<int>(k);
    residuals.push_back(core::imu_residual(i, i + 1, pre, gravity));
  }
  core::Options options;
  options.method = core::Method::GaussNewton;
  options.step_tolerance = 1e-6;
  Smoothed out;
  out.result = core::optimize(variables, residuals, options);
  for (const Vector& x : out.result.state) {
    auto [nav, bias] = core::to_inertial(x);
    out.states.push_back(nav);
    out.biases.push_back(bias);
  }
  return out;
}

}  // namespace slam::inertial
