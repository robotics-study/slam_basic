#pragma once

// Motion models: p(x' | x, u) from noisy velocities and from noisy odometry, and wheel
// calibration. C++ mirror of python/slam/foundations/motion_models.py, same operation order.
//
// Both models perturb three numbers that describe one step and map them to a relative pose
// (Thrun, Burgard & Fox, Probabilistic Robotics, ch. 5). A sample applies the map to a
// perturbed triple. The density inverts the map, so it carries the determinant of the
// Jacobian; without it the values are not a density over poses. The covariance uses the
// same Jacobian to first order.
//
// The wheel calibration is the bidirectional square path of Borenstein & Feng (T-RA 1996).

#include <array>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::foundations {

// --- velocity motion model ---

// Constant velocities v (m/s) and w (rad/s) held for dt seconds.
struct Velocity {
  double v = 0.0;
  double w = 0.0;
  double dt = 1.0;
};
using VelocityNoise = std::array<double, 6>;

// Variances of v, of w and of the additional rotation rate g.
std::array<double, 3> velocity_variances(const Velocity& u, const VelocityNoise& alpha);
// The arc in the robot frame. Written with its chord: length v dt sin(a)/a in the direction
// a = w dt / 2, which needs no special case for straight motion.
core::Twist velocity_motion(const Velocity& u, double g = 0.0);
// Derivative of velocity_motion with respect to (v, w, g), at g = 0.
core::Matrix velocity_jacobian(const Velocity& u);
// First-order covariance of the relative pose, in the robot frame.
core::Matrix velocity_covariance(const Velocity& u, const VelocityNoise& alpha);
core::Pose sample_velocity(const core::Pose& pose, const Velocity& u, const VelocityNoise& alpha,
                           core::Rng& rng);
// p(after | pose, u) for arcs of less than half a turn. The variances must be positive.
double velocity_density(const core::Pose& after, const core::Pose& pose, const Velocity& u,
                        const VelocityNoise& alpha);

// --- odometry motion model ---

// A relative pose as a turn, a straight drive and a second turn.
struct Turns {
  double rot1 = 0.0;
  double trans = 0.0;
  double rot2 = 0.0;
};
using OdometryNoise = std::array<double, 4>;

// The decomposition with the smaller first turn: a displacement that points backwards is a
// drive in reverse, not a half turn followed by a drive forwards.
Turns decompose(const core::Twist& m);
core::Twist turns_motion(const Turns& d);
std::array<double, 3> turns_variances(const Turns& d, const OdometryNoise& alpha);
// Derivative of turns_motion with respect to (rot1, trans, rot2).
core::Matrix turns_jacobian(const Turns& d);
// First-order covariance of the relative pose, in the robot frame.
core::Matrix odometry_covariance(const core::Twist& m, const OdometryNoise& alpha);
// `m` is the relative pose reported by the odometry.
core::Pose sample_odometry(const core::Pose& pose, const core::Twist& m,
                           const OdometryNoise& alpha, core::Rng& rng);
// p(after | pose, m). The variances must be positive.
double odometry_density(const core::Pose& after, const core::Pose& pose, const core::Twist& m,
                        const OdometryNoise& alpha);

// --- wheel odometry and its calibration ---

// Diameters of the two wheels relative to the nominal one, and the wheelbase (m).
struct Wheels {
  double left = 1.0;
  double right = 1.0;
  double base = 1.0;
};

// Relative pose after the wheels rolled `left` and `right` meters.
core::Twist wheel_motion(double left, double right, double base);

// True poses of a robot that drives a square according to its own odometry: the start, then
// the pose after each straight side and each turn on the spot. The odometry computes with
// `believed`, the robot rolls on `actual`.
std::vector<core::Pose> square_path(const Wheels& actual, const Wheels& believed, double side,
                                    bool clockwise);

// Wheels that explain where the robot stopped after a clockwise and a counterclockwise
// square, both measured from its start. The mean diameter is kept, because a square of the
// wrong size still closes.
Wheels calibrate(const Wheels& believed, double side, const core::Point& cw,
                 const core::Point& ccw);

}  // namespace slam::foundations
