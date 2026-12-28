#pragma once

// Interpolation of rotations and first-order propagation of pose uncertainty, the
// derivations of the page "Rotations, Poses and Lie Groups". C++ mirror of
// python/slam/foundations/lie_groups.py, same operation order.
//
// The group operations are in core/se3. This module adds what the page compares: a path
// through Euler angles against the shortest one, and the covariance of a pose expressed in
// the tangent space, which stays accurate where a Gaussian over (x, y, theta) does not
// (Barfoot & Furgale, T-RO 30(3), 2014).

#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::foundations {

// Interpolates roll, pitch and yaw (rad) separately.
core::Rotation euler_interpolation(const core::Vec3& start, const core::Vec3& end, double s);
// a Exp(s Log(a^T b)): the shortest path on SO(3), at constant angular velocity.
core::Rotation geodesic(const core::Rotation& a, const core::Rotation& b, double s);
// Angle of the rotation a^T b, in [0, pi].
double angle_between(const core::Rotation& a, const core::Rotation& b);

// T = mean Exp(xi) with xi ~ N(0, covariance). The perturbation xi = (rho, phi) acts on
// the right, so it is expressed in the body frame of the mean.
struct UncertainPose {
  core::Pose3 mean;
  core::Matrix covariance;
};

core::Pose3 perturb(const core::Pose3& mean, const core::Vector& xi);
// The xi with pose = mean Exp(xi).
core::Vector error(const core::Pose3& mean, const core::Pose3& pose);

// Covariance of the same error written on the left, T = Exp(xi') mean.
core::Matrix world_covariance(const UncertainPose& a);
// T^-1 = Exp(-xi) mean^-1 = mean^-1 Exp(-Ad xi).
UncertainPose inverted(const UncertainPose& a);
// a b for independent errors, to first order: the error of a is carried through b.
UncertainPose compound(const UncertainPose& a, const UncertainPose& b);
// Estimates after 0, 1, ..., count equal steps from an exactly known start.
std::vector<UncertainPose> repeat(const core::Pose3& start, const UncertainPose& step, int count);

// The (x, y, heading) part of a 6x6 covariance of motion in the plane.
core::Matrix planar(const core::Matrix& m);
// Mahalanobis distance e^T covariance^-1 e; infinite for a singular covariance.
double squared_distance(const core::Vector& e, const core::Matrix& covariance);

}  // namespace slam::foundations
