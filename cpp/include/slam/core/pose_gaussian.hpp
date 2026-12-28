#pragma once

// A planar pose with a Gaussian error, and the two operations every estimator applies to
// it. C++ mirror of python/slam/core/pose_gaussian.py, same operation order.
//
// `propagate` moves it by an uncertain motion, to first order (Smith & Cheeseman, IJRR
// 1986). `correct` conditions it on range and bearing measurements of landmarks whose
// positions are known, which is the update of the extended Kalman filter. Errors are
// additive in the order (x, y, theta) in the world frame, with theta wrapped.

#include <array>
#include <utility>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// A pose with the covariance of its error, in the order (x, y, theta), world frame.
struct PoseEstimate {
  Pose pose;
  Matrix covariance;
};

// Measured minus predicted (range, bearing) of one landmark, and H = d(prediction)/dx.
struct Innovation {
  Vector y;
  Matrix h;
};

// Derivatives of pose (+) u with respect to the pose (F) and to the motion (G).
std::pair<Matrix, Matrix> motion_jacobians(const Pose& pose, const Twist& u);

// One motion step: compose the pose and propagate the covariance. `q` is the covariance
// of u in the robot frame.
PoseEstimate propagate(const PoseEstimate& estimate, const Twist& u, const Matrix& q);

Innovation innovation(const Pose& pose, const Point& landmark, double z_range, double z_bearing);

// EKF update with all measurements of one step at once. Every row of H is evaluated at the
// same prediction, so the order of the measurements does not matter. `r` holds the
// variances of range and bearing. The covariance is updated in Joseph form.
PoseEstimate correct(const PoseEstimate& estimate, const std::vector<Innovation>& seen,
                     const Vector& r);

// Standard deviations of (x, y, theta) and the correlation of x with y (0 when one of them
// is known exactly). Together they fix the error ellipse of the position.
std::pair<std::array<double, 3>, double> deviations(const Matrix& covariance);

}  // namespace slam::core
