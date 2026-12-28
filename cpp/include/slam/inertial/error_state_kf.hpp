#pragma once

#include <optional>
#include <set>
#include <string>
#include <vector>

#include "slam/core/error_state.hpp"
#include "slam/core/estimator.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

// Visual-inertial localization with an iterated error-state Kalman filter. The C++ mirror of
// python/slam/inertial/error_state_kf.py, operation for operation.
//
// The IMU propagates rotation, position, velocity, biases and gravity at the rate of its
// samples, and every camera frame corrects them with the pixels of points whose positions and
// ids are known (Solà, arXiv:1711.02508, for the error state; Bell & Cathey, IEEE TAC 38(2),
// 1993, for the iterated update). The filter itself is core/error_state. This class adds the
// camera as a measurement, a gate against wrong matches and the start.
//
// `iterations` = 1 is the error-state EKF. `yaw_error_deg` turns the assumed start away from
// the declared one: it makes the first update nonlinear enough to tell the two apart.

namespace slam::inertial {

// Measured minus predicted pixel, and the 2x6 derivative of the prediction with respect to
// (dtheta, dp).
struct PixelError {
  core::Vector r;
  core::Matrix h;
};

// Empty when the point is not at least depth_min in front of the camera.
std::optional<PixelError> pixel_error(const core::CameraConfig& camera,
                                      const core::Pose3& body_camera, const core::NavState& nav,
                                      const core::Vec3& point, const core::Feature& pixel);
// r^T (H P H^T + variance I)^-1 r for one pixel.
double squared_distance(const PixelError& e, const core::Matrix& cov, double variance);

class ErrorStateKf final : public core::Estimator {
 public:
  explicit ErrorStateKf(core::ParamSet params);

  std::string name() const override { return "error_state_kf"; }
  std::set<core::Capability> required_capabilities() const override {
    return {core::Capability::IMU, core::Capability::CAMERA, core::Capability::CAMERA_IDS};
  }
  void update(const core::Step& step, core::TraceRecorder* recorder) override;
  core::EstimateResult finalize(core::TraceRecorder* recorder) override;

  // The declared start, turned by the yaw error about the vertical through the body. The
  // variance of the heading is added about the same axis.
  core::Belief start(const core::StartState& declared) const;
  // The belief at the stamp of the step, before its camera frame.
  core::Belief predict(const core::Step& step) const;
  // The features that agree with the prior.
  std::vector<core::Feature> accepted(const core::Belief& belief,
                                      const std::vector<core::Feature>& features) const;
  core::Update correct(const core::Belief& belief,
                       const std::vector<core::Feature>& features) const;
  // After the last step.
  const core::Belief& belief() const { return belief_; }

 private:
  void begin();
  std::optional<PixelError> error(const core::InertialState& x, const core::Feature& f) const;
  void emit(int t, core::TraceRecorder* recorder);

  core::ImuNoise noise_;
  double gravity_;
  core::CameraConfig camera_;
  int iterations_;
  double tolerance_;
  double gate_;
  double yaw_error_;
  double sigma_yaw_;
  double sigmas_[6];
  std::vector<core::Vec3> points_;
  core::Pose3 body_camera_;
  core::Belief belief_;
  std::optional<core::ImuSample> last_;
  std::vector<core::Pose> poses_;
};

}  // namespace slam::inertial
