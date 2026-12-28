#pragma once

#include <initializer_list>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

// Factors of the planar SLAM graph: error, Jacobians and information of one measurement.
// The C++ mirror of python/slam/core/factors.py, operation for operation.
//
// Every error is MEASURED MINUS PREDICTED (Konolige et al., IROS 2010; Grisetti et al.,
// 2010), with the angle wrapped to [-pi, pi), and the Jacobians are derivatives of that
// error, so a solver minimizes sum e' Omega e by solving H d = -b.
//
// The update of a pose is additive in the world frame with the heading wrapped
// (retract_pose), as in SPA, not the exponential map of SE(2). The Jacobians are
// derivatives with respect to that increment. A pose in 3D has no such shortcut and is
// updated through the exponential map (retract_pose3).

namespace slam::core {

// Diagonal matrix; the information of independent measurement components.
Matrix diagonal(std::initializer_list<double> entries);
// Information of a planar pose measurement whose three components are independent.
Matrix pose_information(double sigma_xy, double sigma_theta);

// --- variables ---

Vector retract_pose(const Vector& value, const Vector& delta);
Variable pose_variable(const Pose& pose, bool fixed = false);
Variable point_variable(double x, double y);
Pose to_pose(const Vector& value);

// A pose in 3D is stored as the nine entries of the rotation, row-major, then the
// translation. Its increment (rho, phi) is a perturbation in the body frame, T Exp(delta).
Vector retract_pose3(const Vector& value, const Vector& delta);
Variable pose3_variable(const Pose3& pose, bool fixed = false);
Pose3 to_pose3(const Vector& value);

// --- relative pose between two poses (odometry, scan matching, loop closure) ---

// z minus the pose of j seen from i: (R_i'(t_j - t_i), theta_j - theta_i).
Vector between_error(const Vector& xi, const Vector& xj, const Twist& z);
// Derivatives of between_error with respect to pose i and pose j.
std::vector<Matrix> between_jacobians(const Vector& xi, const Vector& xj);
Residual between_residual(int i, int j, const Twist& z, const Matrix& information);

// --- range and bearing from a pose to a point landmark ---

// (range, bearing) measured minus predicted; the order matches R = diag(sr^2, sb^2).
Vector bearing_range_error(const Vector& x, const Vector& landmark, double z_range,
                           double z_bearing);
// Undefined (non-finite) when the landmark coincides with the robot: the bearing has no
// value there.
std::vector<Matrix> bearing_range_jacobians(const Vector& x, const Vector& landmark);
Residual bearing_range_residual(int i, int landmark, double z_range, double z_bearing,
                                const Matrix& information);

// --- prior on one pose ---

// Anchors pose i in the world frame. One such factor removes the gauge freedom.
Residual prior_residual(int i, const Pose& pose, const Matrix& information);

}  // namespace slam::core
