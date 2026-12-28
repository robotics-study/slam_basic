#include "slam/lidar_odometry/fast_lio.hpp"

#include <array>
#include <utility>

#include "slam/core/alignment.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::lidar_odometry {

using core::Cloud;
using core::Matrix;
using core::Pose3;
using core::Vec3;
using core::Vector;

namespace {

// The covariance with the variance sigma^2 on the three axes of every part.
Matrix diagonal(const std::array<double, 6>& sigmas) {
  Matrix cov = core::zeros(core::kErrorDim, core::kErrorDim);
  for (int i = 0; i < core::kErrorDim; ++i) cov[i][i] = sigmas[i / 3] * sigmas[i / 3];
  return cov;
}

}  // namespace

Observation observe(const core::NavState& nav, const Cloud& features, const core::KdTree& tree,
                    const core::Neighborhood& near, double sigma, double max_residual) {
  const Cloud y = core::moved({nav.r, nav.p}, features);
  const double weight = 1.0 / (sigma * sigma);
  core::NormalEquations equations;
  Observation out;
  for (const core::Pair& pair : core::map_pairs(y, tree, false, near)) {
    const Vec3& p = y[pair.who];
    const Vec3 e{p[0] - pair.q[0], p[1] - pair.q[1], p[2] - pair.q[2]};
    if (!(core::squared_error(e, pair.projector) < max_residual * max_residual)) continue;
    equations.add({p[0] - nav.p[0], p[1] - nav.p[1], p[2] - nav.p[2]}, e, pair.projector, weight);
    ++out.planes;
  }
  // NormalEquations moves the points by (rho, phi) about the body: rho = dp, phi = R dtheta.
  Matrix by_error = core::zeros(6, 6);
  for (int c = 0; c < 3; ++c) {
    for (int k = 0; k < 3; ++k) by_error[c][3 + k] = nav.r[3 * k + c];
    by_error[3 + c][c] = 1.0;
  }
  const Vector g = equations.b();
  out.b = Vector(6, 0.0);
  for (int c = 0; c < 6; ++c) {
    for (int k = 0; k < 6; ++k) out.b[c] -= by_error[c][k] * g[k];
  }
  out.lam = core::congruence(by_error, equations.h());
  return out;
}

FastLio::FastLio(core::ParamSet params)
    : Estimator(std::move(params)),
      inertial_(params_.get_string("motion") == "imu"),
      compensated_(params_.get_string("compensation") == "backward"),
      noise_{params_.get_float("sigma_gyro"), params_.get_float("sigma_accel"),
             params_.get_float("sigma_gyro_walk"), params_.get_float("sigma_accel_walk")},
      gravity_(params_.get_float("gravity")),
      start_cov_(diagonal({0.0, 0.0, params_.get_float("sigma_velocity"),
                           params_.get_float("sigma_gyro_bias"),
                           params_.get_float("sigma_accel_bias"),
                           params_.get_float("sigma_gravity")})),
      assumed_cov_(diagonal({params_.get_float("sigma_turn"), params_.get_float("sigma_step"),
                             0.0, 0.0, 0.0, 0.0})),
      window_(params_.get_int("window")),
      threshold_(params_.get_float("curvature")),
      near_{params_.get_int("neighbors"), params_.get_float("neighbor_radius"),
            params_.get_float("plane_thickness") * params_.get_float("plane_thickness")},
      sigma_(params_.get_float("sigma_plane")),
      max_residual_(params_.get_float("max_residual")),
      iterations_(params_.get_int("iterations")),
      tolerance_(params_.get_float("tolerance")),
      voxel_(params_.get_float("voxel")) {}

void FastLio::begin() {
  const core::Episode& episode = *episode_;
  const core::StartState& start = *episode.start;
  lidar_.emplace(*episode.lidar, *episode.tick);
  period_ = static_cast<double>(episode.lidar->every) * *episode.tick;
  motion_ = core::first_motion(start, period_);
  belief_.state = {{start.pose.r, start.pose.t, start.velocity}, {}, {0.0, 0.0, -gravity_}};
  belief_.cov = start_cov_;
}

void FastLio::update(const core::Step& step, core::TraceRecorder* recorder) {
  if (step.t == 0) begin();
  if (inertial_) propagate(step.imu);
  if (step.cloud) add(lidar_->decode(*step.cloud));
  const core::Pose planar = core::planar_pose(pose());
  poses_.push_back(planar);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, planar);
    recorder->pose3_estimated(step.t, pose());
  }
}

void FastLio::propagate(const std::vector<core::ImuSample>& samples) {
  for (const core::ImuSample& sample : samples) {
    if (!samples_.empty()) belief_ = core::propagate(belief_, samples_.back(), sample, noise_);
    samples_.push_back(sample);
  }
}

core::PoseAt FastLio::during_sweep() const {
  if (!inertial_) return core::constant_velocity(motion_, period_);
  const core::InertialState& x = belief_.state;
  return core::backward_propagation(samples_, x.nav, x.bias, x.gravity);
}

void FastLio::add(const std::vector<core::LidarPoint>& returns) {
  const Pose3 previous = pose();
  if (!inertial_) assume_constant_velocity();
  Cloud raw;
  std::vector<int> ring;
  for (const core::LidarPoint& p : returns) {
    raw.push_back(p.point);
    ring.push_back(p.ring);
  }
  const std::vector<int> found =
      core::extract(raw, ring, window_, threshold_, voxel_).plane_targets;
  Cloud features = core::moved(lidar_->mount(), core::selected(raw, found));
  if (compensated_) {
    std::vector<double> offset;
    for (int i : found) offset.push_back(returns[i].offset);
    features = core::deskew(features, offset, during_sweep());
  }
  if (samples_.size() > 1) samples_.erase(samples_.begin(), samples_.end() - 1);
  if (!map_.empty()) correct(features);
  if (!inertial_) {
    // Through the logarithm, because rounding errors in the rotation would otherwise be fed
    // back into the next prediction and grow exponentially.
    const auto [rho, phi] = core::se3_log(core::compose(core::inverse(previous), pose()));
    motion_ = core::se3_exp(rho, phi);
  }
  for (const Vec3& p : core::moved(pose(), features)) map_.push_back(p);
  map_ = core::selected(map_, core::voxel_filter(map_, voxel_));
}

void FastLio::assume_constant_velocity() {
  const Pose3 next = core::compose(pose(), motion_);
  belief_.state.nav.r = next.r;
  belief_.state.nav.p = next.t;
  belief_.cov = assumed_cov_;
}

void FastLio::correct(const Cloud& features) {
  const core::KdTree tree(map_);
  const core::Measure measure = [&](const core::InertialState& x) {
    const Observation seen = observe(x.nav, features, tree, near_, sigma_, max_residual_);
    planes_ = seen.planes;
    core::Information info;
    for (int r = 0; r < 6; ++r) {
      info.b[r] = seen.b[r];
      for (int c = 0; c < 6; ++c) info.lam[r][c] = seen.lam[r][c];
    }
    return info;
  };
  belief_ = core::iterated_update(belief_, measure, iterations_, tolerance_).belief;
}

core::EstimateResult FastLio::finalize(core::TraceRecorder*) {
  core::EstimateResult out;
  out.poses = poses_;
  return out;
}

}  // namespace slam::lidar_odometry
