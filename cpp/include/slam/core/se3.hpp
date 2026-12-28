#pragma once

#include <array>
#include <utility>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Rigid motions in 3D: the only place that holds SO(3)/SE(3) formulas.
//
// Mirrors python/slam/core/se3.py. Pose3{r, t} is T_ab: it maps coordinates in frame b to
// frame a, x_a = R x_b + t, with R stored row-major. Sums are evaluated left to right in
// both languages, so results are bit-identical (spec/data_formats.md, "SE(3)").
//
// Tangent vectors are (rho, phi) with the translational part first and describe
// T = Exp(rho, phi) (Solà, Deray & Atchuthan, "A micro Lie theory for state estimation in
// robotics", arXiv:1812.01537). The left Jacobian Jl of Exp satisfies
// Exp(xi + d) = Exp(Jl(xi) d) Exp(xi) to first order, and the right one is Jr(xi) = Jl(-xi).

using Quaternion = std::array<double, 4>;  // (x, y, z, w)

inline constexpr Rotation kIdentity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

Rotation multiply(const Rotation& a, const Rotation& b);
Rotation transpose(const Rotation& r);
Vec3 rotate(const Rotation& r, const Vec3& v);

// T_ac = T_ab T_bc.
Pose3 compose(const Pose3& a, const Pose3& b);
Pose3 inverse(const Pose3& a);
// Coordinates of the point p of frame b in frame a.
Vec3 act(const Pose3& a, const Vec3& p);
// Coordinates of the point p of frame a in frame b, without forming the inverse.
Vec3 act_inverse(const Pose3& a, const Vec3& p);

// R_z(yaw) R_y(pitch) R_x(roll).
Rotation from_rpy(double roll, double pitch, double yaw);
// Angular velocity in body axes of from_rpy(roll, pitch, yaw) while the three angles change at
// `rates` (roll, pitch, yaw). It does not depend on yaw itself.
Vec3 body_rate(double roll, double pitch, const Vec3& rates);
// The yaml form [x, y, z, roll, pitch, yaw] with angles in degrees.
Pose3 from_degrees(const Vec6& values);
// The planar pose p as a motion in 3D (z = 0, rotation about z).
Pose3 lift(const Pose& p);
// The pose seen from above: (x, y, yaw), with the yaw of `from_rpy`.
Pose planar_pose(const Pose3& a);

// Unit quaternion with w >= 0. Divides by its largest component.
Quaternion to_quaternion(const Rotation& r);
Rotation from_quaternion(const Quaternion& q);

Rotation so3_exp(const Vec3& phi);
// Rotation vector with angle in [0, pi].
Vec3 so3_log(const Rotation& r);
Pose3 se3_exp(const Vec3& rho, const Vec3& phi);
// (rho, phi) with se3_exp(rho, phi) = a.
std::pair<Vec3, Vec3> se3_log(const Pose3& a);
// a Exp(s Log(a^-1 b)): constant body velocity from a (s = 0) to b (s = 1).
Pose3 interpolate(const Pose3& a, const Pose3& b, double s);

// [v]_x, the matrix with [v]_x w = v x w.
Rotation skew(const Vec3& v);
// I + (1 - cos)/theta^2 [phi]_x + (theta - sin)/theta^3 [phi]_x^2. The average of the
// rotations Exp(s phi) over 0 <= s <= 1. The inverse exists for angles below 2 pi.
Rotation so3_left_jacobian(const Vec3& phi);
Rotation so3_left_jacobian_inverse(const Vec3& phi);

// The 6x6 matrix Ad with a Exp(xi) a^-1 = Exp(Ad xi).
Matrix adjoint(const Pose3& a);
Matrix se3_left_jacobian(const Vec3& rho, const Vec3& phi);
Matrix se3_left_jacobian_inverse(const Vec3& rho, const Vec3& phi);

}  // namespace slam::core
