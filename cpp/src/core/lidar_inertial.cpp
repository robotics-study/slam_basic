#include "slam/core/lidar_inertial.hpp"

#include "slam/core/alignment.hpp"
#include "slam/core/linalg.hpp"

namespace slam::core {

Observation observe(const NavState& nav, const Cloud& features, const NearestPoints& tree,
                    const Neighborhood& near, double sigma, double max_residual) {
  const Cloud y = moved({nav.r, nav.p}, features);
  const double weight = 1.0 / (sigma * sigma);
  NormalEquations equations;
  Observation out;
  for (const Pair& pair : map_pairs(y, tree, false, near)) {
    const Vec3& p = y[pair.who];
    const Vec3 e{p[0] - pair.q[0], p[1] - pair.q[1], p[2] - pair.q[2]};
    if (!(squared_error(e, pair.projector) < max_residual * max_residual)) continue;
    equations.add({p[0] - nav.p[0], p[1] - nav.p[1], p[2] - nav.p[2]}, e, pair.projector, weight);
    ++out.planes;
  }
  // NormalEquations moves the points by (rho, phi) about the body: rho = dp, phi = R dtheta.
  Matrix by_error = zeros(6, 6);
  for (int c = 0; c < 3; ++c) {
    for (int k = 0; k < 3; ++k) by_error[c][3 + k] = nav.r[3 * k + c];
    by_error[3 + c][c] = 1.0;
  }
  const Vector g = equations.b();
  out.b = Vector(6, 0.0);
  for (int c = 0; c < 6; ++c) {
    for (int k = 0; k < 6; ++k) out.b[c] -= by_error[c][k] * g[k];
  }
  out.lam = congruence(by_error, equations.h());
  return out;
}

Matrix diagonal(const std::array<double, 6>& sigmas) {
  Matrix cov = zeros(kErrorDim, kErrorDim);
  for (int i = 0; i < kErrorDim; ++i) cov[i][i] = sigmas[i / 3] * sigmas[i / 3];
  return cov;
}

LidarInertialFilter::LidarInertialFilter(const ParamSet& params, const StartState& start)
    : belief{{{start.pose.r, start.pose.t, start.velocity},
              {},
              {0.0, 0.0, -params.get_float("gravity")}},
             diagonal({0.0, 0.0, params.get_float("sigma_velocity"),
                       params.get_float("sigma_gyro_bias"), params.get_float("sigma_accel_bias"),
                       params.get_float("sigma_gravity")})},
      noise_{params.get_float("sigma_gyro"), params.get_float("sigma_accel"),
             params.get_float("sigma_gyro_walk"), params.get_float("sigma_accel_walk")},
      near_{params.get_int("neighbors"), params.get_float("neighbor_radius"),
            params.get_float("plane_thickness") * params.get_float("plane_thickness")},
      sigma_(params.get_float("sigma_plane")),
      max_residual_(params.get_float("max_residual")),
      iterations_(params.get_int("iterations")),
      tolerance_(params.get_float("tolerance")) {}

void LidarInertialFilter::propagate(const std::vector<ImuSample>& samples) {
  for (const ImuSample& sample : samples) {
    if (!samples_.empty()) belief = core::propagate(belief, samples_.back(), sample, noise_);
    samples_.push_back(sample);
  }
}

PoseAt LidarInertialFilter::end_sweep() {
  const InertialState& x = belief.state;
  PoseAt pose_at = backward_propagation(samples_, x.nav, x.bias, x.gravity);
  if (samples_.size() > 1) samples_.erase(samples_.begin(), samples_.end() - 1);
  return pose_at;
}

void LidarInertialFilter::correct(const Cloud& points, const NearestPoints& tree) {
  const Measure measure = [&](const InertialState& x) {
    const Observation seen = observe(x.nav, points, tree, near_, sigma_, max_residual_);
    planes = seen.planes;
    Information info;
    for (int r = 0; r < 6; ++r) {
      info.b[r] = seen.b[r];
      for (int c = 0; c < 6; ++c) info.lam[r][c] = seen.lam[r][c];
    }
    return info;
  };
  belief = iterated_update(belief, measure, iterations_, tolerance_).belief;
}

}  // namespace slam::core
