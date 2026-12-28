"""Factors of the planar SLAM graph: error, Jacobians and information of one measurement.

Mirrors the C++ `core/factors.hpp`. A factor compares one measurement with the value
the current variables predict. Every error here is MEASURED MINUS PREDICTED (Konolige
et al., IROS 2010; Grisetti et al., 2010), with the angle wrapped to [-pi, pi), and the
Jacobians are derivatives of that error, so a solver minimizes sum e' Omega e by
solving H d = -b with H = sum J' Omega J and b = sum J' Omega e.

The update of a pose is additive in the world frame with the heading wrapped
(`retract_pose`), as in SPA, not the exponential map of SE(2). The Jacobians below are
derivatives with respect to that increment. A pose in 3D has no such shortcut and is
updated through the exponential map (`retract_pose3`). Operation order is part of the contract:
C++ and TypeScript evaluate the same expressions in the same order.
"""

from __future__ import annotations

import math

from .geometry import pose_minus, wrap
from .least_squares import Matrix, Residual, Variable, Vector
from .se3 import compose, se3_exp
from .types import Pose, Pose3, Twist


def diagonal(*entries: float) -> Matrix:
    """Diagonal matrix; the information of independent measurement components."""
    n = len(entries)
    return [[entries[i] if i == j else 0.0 for j in range(n)] for i in range(n)]


def pose_information(sigma_xy: float, sigma_theta: float) -> Matrix:
    """Information of a planar pose measurement whose three components are independent."""
    w_xy = 1.0 / (sigma_xy * sigma_xy)
    return diagonal(w_xy, w_xy, 1.0 / (sigma_theta * sigma_theta))


# --- variables ----------------------------------------------------------------


def retract_pose(value: Vector, delta: Vector) -> Vector:
    return [value[0] + delta[0], value[1] + delta[1], wrap(value[2] + delta[2])]


def pose_variable(pose: Pose, fixed: bool = False) -> Variable:
    return Variable([pose.x, pose.y, pose.theta], 3, retract_pose, fixed)


def point_variable(x: float, y: float) -> Variable:
    return Variable([x, y], 2)


def to_pose(value: Vector) -> Pose:
    return Pose(value[0], value[1], value[2])


def to_pose3(value: Vector) -> Pose3:
    """Nine entries of the rotation, row-major, then the translation."""
    return Pose3(
        (value[0], value[1], value[2], value[3], value[4], value[5], value[6], value[7], value[8]),
        (value[9], value[10], value[11]),
    )


def retract_pose3(value: Vector, delta: Vector) -> Vector:
    """T Exp(delta) with delta = (rho, phi): a perturbation in the body frame."""
    moved = compose(
        to_pose3(value), se3_exp((delta[0], delta[1], delta[2]), (delta[3], delta[4], delta[5]))
    )
    return [*moved.r, *moved.t]


def pose3_variable(pose: Pose3, fixed: bool = False) -> Variable:
    return Variable([*pose.r, *pose.t], 6, retract_pose3, fixed)


# --- relative pose between two poses (odometry, scan matching, loop closure) ----


def between_error(xi: Vector, xj: Vector, z: Twist) -> Vector:
    """z minus the pose of j seen from i: (R_i'(t_j - t_i), theta_j - theta_i)."""
    h = pose_minus(to_pose(xi), to_pose(xj))
    return [z.dx - h.dx, z.dy - h.dy, wrap(z.dtheta - h.dtheta)]


def between_jacobians(xi: Vector, xj: Vector) -> tuple[Matrix, Matrix]:
    dx = xj[0] - xi[0]
    dy = xj[1] - xi[1]
    c = math.cos(xi[2])
    s = math.sin(xi[2])
    return (
        [[c, s, s * dx - c * dy], [-s, c, c * dx + s * dy], [0.0, 0.0, 1.0]],
        [[-c, -s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]],
    )


def between_residual(i: int, j: int, z: Twist, information: Matrix) -> Residual:
    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        return between_error(x[0], x[1], z), list(between_jacobians(x[0], x[1]))

    return Residual((i, j), information, evaluate)


# --- range and bearing from a pose to a point landmark --------------------------


def bearing_range_error(
    x: Vector, landmark: Vector, z_range: float, z_bearing: float
) -> Vector:
    """(range, bearing) measured minus predicted; the order matches R = diag(sr^2, sb^2)."""
    dx = landmark[0] - x[0]
    dy = landmark[1] - x[1]
    r_hat = math.sqrt(dx * dx + dy * dy)
    return [z_range - r_hat, wrap(z_bearing - wrap(math.atan2(dy, dx) - x[2]))]


def bearing_range_jacobians(x: Vector, landmark: Vector) -> tuple[Matrix, Matrix]:
    """Undefined when the landmark coincides with the robot (range 0): the bearing has
    no value there, and the division raises instead of returning a silent infinity."""
    dx = landmark[0] - x[0]
    dy = landmark[1] - x[1]
    r2 = dx * dx + dy * dy
    r_hat = math.sqrt(r2)
    return (
        [[dx / r_hat, dy / r_hat, 0.0], [-dy / r2, dx / r2, 1.0]],
        [[-dx / r_hat, -dy / r_hat], [dy / r2, -dx / r2]],
    )


def bearing_range_residual(
    i: int, landmark: int, z_range: float, z_bearing: float, information: Matrix
) -> Residual:
    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        return (
            bearing_range_error(x[0], x[1], z_range, z_bearing),
            list(bearing_range_jacobians(x[0], x[1])),
        )

    return Residual((i, landmark), information, evaluate)


# --- prior on one pose ----------------------------------------------------------


def prior_residual(i: int, pose: Pose, information: Matrix) -> Residual:
    """Anchors pose i in the world frame. One such factor removes the gauge freedom."""

    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        error = [pose.x - x[0][0], pose.y - x[0][1], wrap(pose.theta - x[0][2])]
        return error, [diagonal(-1.0, -1.0, -1.0)]

    return Residual((i,), information, evaluate)
