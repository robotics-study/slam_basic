#include "slam/filtering/ekf_localization.hpp"

#include <stdexcept>
#include <utility>

#include "slam/core/geometry.hpp"

namespace slam::filtering {

using namespace slam::core;

namespace {

// Covariance of independent errors in x, y and theta.
Matrix diagonal(double sigma_xy, double sigma_theta) {
  const double xy = sigma_xy * sigma_xy;
  return {{xy, 0.0, 0.0}, {0.0, xy, 0.0}, {0.0, 0.0, sigma_theta * sigma_theta}};
}

}  // namespace

EkfLocalization::EkfLocalization(ParamSet params) : Estimator(std::move(params)) {
  estimate_ = {{params_.get_float("x0"), params_.get_float("y0"),
                params_.get_float("theta_deg") * (kPi / 180.0)},
               diagonal(params_.get_float("start_sigma_xy"),
                        params_.get_float("start_sigma_theta"))};
  q_ = diagonal(params_.get_float("sigma_xy"), params_.get_float("sigma_theta"));
  const double sigma_range = params_.get_float("sigma_range");
  const double sigma_bearing = params_.get_float("sigma_bearing");
  r_ = {sigma_range * sigma_range, sigma_bearing * sigma_bearing};
}

void EkfLocalization::update(const Step& step, TraceRecorder* recorder) {
  if (step.has_odom) estimate_ = propagate(estimate_, step.odom, q_);
  if (episode_ == nullptr || !episode_->has_landmarks) {
    throw std::invalid_argument("ekf_localization needs a scenario with a landmark map");
  }
  std::vector<Innovation> seen;
  if (step.has_obs) {
    for (const auto& o : step.obs) {
      seen.push_back(innovation(estimate_.pose, episode_->landmarks[static_cast<size_t>(o.id)],
                                o.range, o.bearing));
    }
  }
  estimate_ = correct(estimate_, seen, r_);
  poses_.push_back(estimate_.pose);
  if (recorder != nullptr) {
    const auto [sd, rho] = deviations(estimate_.covariance);
    recorder->pose_estimated(step.t, estimate_.pose, sd, rho);
  }
}

EstimateResult EkfLocalization::finalize(TraceRecorder*) {
  EstimateResult result;
  result.poses = poses_;
  return result;
}

}  // namespace slam::filtering
