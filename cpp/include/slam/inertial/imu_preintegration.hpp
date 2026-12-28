#pragma once

#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/preintegration.hpp"
#include "slam/core/strapdown.hpp"
#include "slam/core/types.hpp"

// What preintegration trades: accuracy of the bias correction, and a factor that recovers the
// biases from the poses of a few keyframes. The increments, their covariance and the factor are
// in core/preintegration. The C++ mirror of python/slam/inertial/imu_preintegration.py,
// operation for operation.

namespace slam::inertial {

// Distance between two increments: rotation (rad), position (m), velocity (m/s).
struct Difference {
  double rotation = 0.0;
  double position = 0.0;
  double velocity = 0.0;
};

Difference difference(const core::NavState& a, const core::NavState& b);

// Error of the increment after the bias changed, against integrating again.
struct Correction {
  Difference uncorrected;
  Difference first_order;
};

Correction correction_error(const std::vector<core::ImuSample>& samples,
                            const core::Preintegrated& pre, const core::ImuBias& bias,
                            const core::ImuNoise& noise);

// A measured pose of keyframe i, for instance from a camera.
core::Residual pose_residual(int i, const core::Pose3& pose, double sigma_theta,
                             double sigma_position);

struct Smoothed {
  std::vector<core::NavState> states;
  std::vector<core::ImuBias> biases;
  core::Result result;
};

// Velocities and biases of the keyframes from their measured poses and the samples between them
// (segment k joins keyframes k and k + 1 and holds both end samples). The increments are formed
// once, with zero bias. At the start the velocities are finite differences of the poses and the
// biases are zero.
Smoothed smooth(const std::vector<std::vector<core::ImuSample>>& segments,
                const std::vector<core::Pose3>& poses, double sigma_theta, double sigma_position,
                const core::ImuNoise& noise, const core::Vec3& gravity);

}  // namespace slam::inertial
