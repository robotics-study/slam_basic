#pragma once

#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Strapdown integration of IMU samples and the linearized error of every step. C++ mirror of
// python/slam/core/strapdown.py, same operation order.
//
// The state is the orientation R of the body in the world, the position p and the velocity v,
// both in world axes. An interval between two samples uses the mean of the two readings, minus
// the biases, and rotates the specific force with the orientation in the middle of the
// interval, which makes the method second order in the sampling interval.
//
// The error of a state is (dtheta, dp, dv) with R_true = R Exp(dtheta), p_true = p + dp and
// v_true = v + dv (Solà, arXiv:1711.02508, local angular error). Transition holds the exact
// derivative of one step with respect to that error, to the biases and to gravity. Filters and
// preintegration both use it: preintegration is the same integration started at the identity
// without gravity.

// Orientation, position and velocity of the body.
struct NavState {
  Rotation r = kIdentity;
  Vec3 p{};
  Vec3 v{};
};

struct ImuBias {
  Vec3 gyro{};
  Vec3 accel{};
};

// Densities of the white noise and of the random walk of the biases, in the units of the
// scenario's imu block.
struct ImuNoise {
  double gyro = 0.0;
  double accel = 0.0;
  double gyro_walk = 0.0;
  double accel_walk = 0.0;
};

// One integration step of length dt. The error after it is, to first order,
//   dtheta' = turn dtheta + turn_bias dbg
//   dv'     = dv + force_turn dtheta + force_gyro dbg + force_accel dba + dt dg
//   dp'     = dp + dt dv + dt/2 (dv' - dv)
struct Transition {
  double dt = 0.0;
  Rotation turn{};
  Rotation turn_bias{};
  Rotation force_turn{};
  Rotation force_gyro{};
  Rotation force_accel{};
};

// Angular rate and specific force of an interval.
struct Motion {
  Vec3 rate{};
  Vec3 force{};
};

// The mean of two successive samples without the biases.
Motion unbiased_mean(const ImuSample& a, const ImuSample& b, const ImuBias& bias);
// The state after dt seconds of constant angular rate and specific force.
NavState advance(const NavState& state, const Motion& motion, const Vec3& gravity, double dt);
// The derivative of `advance` at a state with orientation r.
Transition linearize(const Rotation& r, const Motion& motion, double dt);

// F m for the transition F of the error (dtheta, dp, dv, dbg, dba) or (..., dg), whose
// dimension, 15 or 18, is the number of rows of m. The rows of the biases and of gravity do not
// change, and the zero blocks of F are skipped.
Matrix apply_transition(const Transition& step, const Matrix& m);
// F P F^T + Q. The noise of the angular rate is isotropic, and so is that of the specific
// force, hence no rotation appears in Q; terms of higher order in dt that couple the gyroscope
// noise with the velocity are left out.
Matrix propagate_covariance(const Transition& step, const Matrix& p, const ImuNoise& noise);

// What samples taken at rest determine: roll and pitch, and the biases except the part of the
// accelerometer bias that is perpendicular to gravity.
struct Alignment {
  Rotation r = kIdentity;
  ImuBias bias;
};

// The mean angular rate at rest is the gyroscope bias. The mean specific force is the reaction
// to gravity plus the accelerometer bias; its direction gives roll and pitch, and its excess
// length is the only part of the bias that shows. The heading is an input.
Alignment align_at_rest(const std::vector<ImuSample>& samples, double gravity, double yaw = 0.0);

}  // namespace slam::core
