#pragma once

#include <utility>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/strapdown.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// IMU preintegration: the samples between two states as one factor. C++ mirror of
// python/slam/core/preintegration.py, same operation order.
//
// The relative increments (dR, dp, dv) are the strapdown integration of the samples started at
// the identity without gravity, so they do not depend on the start state (Lupton & Sukkarieh,
// IEEE T-RO 28(1), 2012; Forster et al., IEEE T-RO 33(1), 2017). They do depend on the bias
// estimate, which enters through its first-order effect as long as the estimate stays close to
// the one used here.

// `increment` holds (dR, dp, dv) for the bias `bias`. `by_bias` is the 9x6 derivative of its
// error (dtheta, dp, dv) with respect to (gyro bias, accel bias), and `cov` the 15x15 covariance
// of (dtheta, dp, dv, dbg, dba).
struct Preintegrated {
  double dt = 0.0;
  ImuBias bias;
  NavState increment;
  Matrix by_bias;
  Matrix cov;
};

Preintegrated preintegrate(const std::vector<ImuSample>& samples, const ImuBias& bias,
                           const ImuNoise& noise);
// The first-order change (dtheta, dp, dv) of the increment when the bias changes.
Vector bias_offset(const Preintegrated& pre, const ImuBias& bias);
// The increment for another bias, without integrating again.
NavState corrected(const Preintegrated& pre, const ImuBias& bias);
// The state after the interval, from the state before it.
NavState predict(const NavState& start, const Preintegrated& pre, const ImuBias& bias,
                 const Vec3& gravity);

// Error of the measurement and its Jacobians with respect to the errors
// (dtheta, dp, dv, dbg, dba) of the two states. The first nine rows compare the motion between
// the states with the increment, the last six the two biases. In the noise-free case the error
// is zero, and its covariance is pre.cov.
Evaluation imu_factor(const Preintegrated& pre, const NavState& si, const ImuBias& bi,
                      const NavState& sj, const ImuBias& bj, const Vec3& gravity);

// --- as a factor of a least-squares problem ---

// Rotation (row-major), position, velocity, gyroscope bias, accelerometer bias.
Vector inertial_value(const NavState& nav, const ImuBias& bias);
std::pair<NavState, ImuBias> to_inertial(const Vector& x);
Variable inertial_variable(const NavState& nav, const ImuBias& bias, bool fixed = false);
// Needs a random walk of both biases, without which the covariance is singular and
// std::invalid_argument is thrown.
Residual imu_residual(int i, int j, const Preintegrated& pre, const Vec3& gravity);

}  // namespace slam::core
