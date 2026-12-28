#include "slam/inertial/error_state_kf.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "slam/core/camera.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/stats.hpp"

namespace slam::inertial {

using core::Belief;
using core::CameraConfig;
using core::Feature;
using core::ImuSample;
using core::InertialState;
using core::Information;
using core::Matrix;
using core::NavState;
using core::Pose3;
using core::Rotation;
using core::Step;
using core::Vec3;
using core::Vector;

namespace {

// The two angles and two positions (dtheta, dp) that a pixel depends on.
constexpr size_t kPose = 6;

double radians(double degrees) { return degrees * (core::kPi / 180.0); }

}  // namespace

std::optional<PixelError> pixel_error(const CameraConfig& camera, const Pose3& body_camera,
                                      const NavState& nav, const Vec3& point,
                                      const Feature& pixel) {
  const Rotation back = core::transpose(nav.r);
  const Vec3 in_body =
      core::rotate(back, {point[0] - nav.p[0], point[1] - nav.p[1], point[2] - nav.p[2]});
  const Vec3 p = core::act_inverse(body_camera, in_body);
  if (p[2] < camera.depth_min) return std::nullopt;
  const core::Pixel predicted = core::project(camera, p);
  const Rotation to_camera = core::transpose(body_camera.r);
  // A rotation of the body by dtheta moves the point by in_body x dtheta in body axes.
  const Rotation by_angle = core::multiply(to_camera, core::skew(in_body));
  const Rotation by_position = core::multiply(to_camera, back);
  Matrix h;
  for (const Vector& j : core::projection_jacobian(camera, p)) {
    Vector row(kPose);
    for (size_t k = 0; k < 3; ++k) {
      row[k] = j[0] * by_angle[k] + j[1] * by_angle[3 + k] + j[2] * by_angle[6 + k];
      row[3 + k] =
          -(j[0] * by_position[k] + j[1] * by_position[3 + k] + j[2] * by_position[6 + k]);
    }
    h.push_back(std::move(row));
  }
  return PixelError{{pixel.u - predicted.u, pixel.v - predicted.v}, std::move(h)};
}

double squared_distance(const PixelError& e, const Matrix& cov, double variance) {
  double ph[2][kPose] = {};
  for (size_t a = 0; a < 2; ++a) {
    for (size_t i = 0; i < kPose; ++i) {
      for (size_t k = 0; k < kPose; ++k) ph[a][i] += e.h[a][k] * cov[k][i];
    }
  }
  double s[2][2] = {{variance, 0.0}, {0.0, variance}};
  for (size_t a = 0; a < 2; ++a) {
    for (size_t b = 0; b < 2; ++b) {
      for (size_t k = 0; k < kPose; ++k) s[a][b] += ph[a][k] * e.h[b][k];
    }
  }
  const Vector& r = e.r;
  const double det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
  const double cross = s[0][1] + s[1][0];
  return (s[1][1] * r[0] * r[0] - cross * r[0] * r[1] + s[0][0] * r[1] * r[1]) / det;
}

ErrorStateKf::ErrorStateKf(core::ParamSet params) : core::Estimator(std::move(params)) {
  const auto get = [this](const char* name) { return params_.get_float(name); };
  noise_ = {get("sigma_gyro"), get("sigma_accel"), get("sigma_gyro_walk"),
            get("sigma_accel_walk")};
  gravity_ = get("gravity");
  camera_.width = params_.get_int("width");
  camera_.height = params_.get_int("height");
  camera_.fx = get("fx");
  camera_.fy = get("fy");
  camera_.cx = get("cx");
  camera_.cy = get("cy");
  camera_.depth_min = get("min_depth");
  camera_.depth_max = std::numeric_limits<double>::infinity();
  camera_.sigma_pixel = get("sigma_pixel");
  iterations_ = params_.get_int("iterations");
  tolerance_ = get("tolerance");
  gate_ = core::chi2_quantile(get("gate_probability"), 2);
  yaw_error_ = radians(get("yaw_error_deg"));
  sigma_yaw_ = radians(get("sigma_yaw_deg"));
  sigmas_[0] = radians(get("sigma_tilt_deg"));
  sigmas_[1] = get("sigma_position");
  sigmas_[2] = get("sigma_velocity");
  sigmas_[3] = get("sigma_gyro_bias");
  sigmas_[4] = get("sigma_accel_bias");
  sigmas_[5] = get("sigma_gravity");
}

void ErrorStateKf::begin() {
  if (!episode_->start || !episode_->body_camera || episode_->points.empty()) {
    throw std::runtime_error("error_state_kf needs a start state, a camera and its points");
  }
  points_ = episode_->points;
  body_camera_ = *episode_->body_camera;
  last_.reset();
  poses_.clear();
  belief_ = start(*episode_->start);
}

Belief ErrorStateKf::start(const core::StartState& declared) const {
  const Rotation r =
      core::multiply(core::from_rpy(0.0, 0.0, yaw_error_), declared.pose.r);
  Matrix cov = core::zeros(core::kErrorDim, core::kErrorDim);
  for (size_t i = 0; i < 18; ++i) cov[i][i] = sigmas_[i / 3] * sigmas_[i / 3];
  for (size_t i = 0; i < 3; ++i) {
    // The third row of r is the vertical in body axes.
    for (size_t j = 0; j < 3; ++j) cov[i][j] += sigma_yaw_ * sigma_yaw_ * r[6 + i] * r[6 + j];
  }
  const NavState nav{r, declared.pose.t, declared.velocity};
  return {{nav, core::ImuBias{}, {0.0, 0.0, -gravity_}}, std::move(cov)};
}

Belief ErrorStateKf::predict(const Step& step) const {
  Belief belief = belief_;
  std::optional<ImuSample> last = last_;
  for (const ImuSample& sample : step.imu) {
    if (last) belief = core::propagate(belief, *last, sample, noise_);
    last = sample;
  }
  return belief;
}

std::vector<Feature> ErrorStateKf::accepted(const Belief& belief,
                                            const std::vector<Feature>& features) const {
  const double variance = camera_.sigma_pixel * camera_.sigma_pixel;
  std::vector<Feature> out;
  for (const Feature& f : features) {
    const std::optional<PixelError> e = error(belief.state, f);
    if (e && squared_distance(*e, belief.cov, variance) <= gate_) out.push_back(f);
  }
  return out;
}

core::Update ErrorStateKf::correct(const Belief& belief,
                                   const std::vector<Feature>& features) const {
  const double weight = 1.0 / (camera_.sigma_pixel * camera_.sigma_pixel);
  const auto measure = [&](const InertialState& x) {
    Information info;
    for (const Feature& f : features) {
      const std::optional<PixelError> e = error(x, f);
      if (!e) continue;
      const Matrix& h = e->h;
      for (size_t i = 0; i < kPose; ++i) {
        info.b[i] += weight * (h[0][i] * e->r[0] + h[1][i] * e->r[1]);
        for (size_t j = 0; j < kPose; ++j) {
          info.lam[i][j] += weight * (h[0][i] * h[0][j] + h[1][i] * h[1][j]);
        }
      }
    }
    return info;
  };
  return core::iterated_update(belief, measure, iterations_, tolerance_);
}

std::optional<PixelError> ErrorStateKf::error(const InertialState& x, const Feature& f) const {
  if (!f.id) throw std::runtime_error("error_state_kf needs features with ids");
  return pixel_error(camera_, body_camera_, x.nav, points_[static_cast<size_t>(*f.id)], f);
}

void ErrorStateKf::update(const Step& step, core::TraceRecorder* recorder) {
  if (step.t == 0) begin();
  belief_ = predict(step);
  if (!step.imu.empty()) last_ = step.imu.back();
  if (step.has_features) belief_ = correct(belief_, accepted(belief_, step.features)).belief;
  emit(step.t, recorder);
}

void ErrorStateKf::emit(int t, core::TraceRecorder* recorder) {
  const NavState& nav = belief_.state.nav;
  const Matrix& cov = belief_.cov;
  const core::Pose pose{nav.p[0], nav.p[1], std::atan2(nav.r[3], nav.r[0])};
  poses_.push_back(pose);
  if (recorder == nullptr) return;
  // The heading changes by the vertical component of the rotation in world axes.
  double yaw = 0.0;
  for (size_t i = 0; i < 3; ++i) {
    for (size_t j = 0; j < 3; ++j) yaw += nav.r[6 + i] * cov[i][j] * nav.r[6 + j];
  }
  recorder->pose_estimated(
      t, pose,
      std::array<double, 3>{std::sqrt(cov[3][3]), std::sqrt(cov[4][4]),
                            std::sqrt(std::max(yaw, 0.0))});
  recorder->pose3_estimated(t, core::compose({nav.r, nav.p}, body_camera_));
}

core::EstimateResult ErrorStateKf::finalize(core::TraceRecorder* /*recorder*/) {
  core::EstimateResult result;
  result.poses = poses_;
  return result;
}

}  // namespace slam::inertial
