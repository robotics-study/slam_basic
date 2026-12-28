"""A planar pose with a Gaussian error, and the two operations every estimator applies to it.

`propagate` moves it by an uncertain motion, to first order (Smith & Cheeseman, IJRR
1986). `correct` conditions it on range and bearing measurements of landmarks whose
positions are known, which is the update of the extended Kalman filter. Dead reckoning,
the motion models, localization on a landmark map and data association share this module.

Errors are additive in the order (x, y, theta) in the world frame, with theta wrapped.
C++ mirror: core/pose_gaussian.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .factors import bearing_range_error, bearing_range_jacobians
from .geometry import pose_compose, wrap
from .least_squares import Matrix, Vector, cholesky, solve_cholesky, zeros
from .linalg import congruence
from .types import Point, Pose, Twist


@dataclass(frozen=True)
class PoseEstimate:
    """A pose with the covariance of its error, in the order (x, y, theta), world frame."""

    pose: Pose
    covariance: Matrix


@dataclass(frozen=True)
class Innovation:
    """Measured minus predicted (range, bearing) of one landmark, and H = d(prediction)/dx."""

    y: Vector
    h: Matrix


def motion_jacobians(pose: Pose, u: Twist) -> tuple[Matrix, Matrix]:
    """Derivatives of pose (+) u with respect to the pose (F) and to the motion (G)."""
    c = math.cos(pose.theta)
    s = math.sin(pose.theta)
    return (
        [[1.0, 0.0, -s * u.dx - c * u.dy], [0.0, 1.0, c * u.dx - s * u.dy], [0.0, 0.0, 1.0]],
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
    )


def propagate(estimate: PoseEstimate, u: Twist, q: Matrix) -> PoseEstimate:
    """One motion step: compose the pose and propagate the covariance. `q` is the
    covariance of u in the robot frame."""
    f, g = motion_jacobians(estimate.pose, u)
    prior = congruence(f, estimate.covariance)
    noise = congruence(g, q)
    covariance = [[prior[r][c] + noise[r][c] for c in range(3)] for r in range(3)]
    return PoseEstimate(pose_compose(estimate.pose, u), covariance)


def innovation(pose: Pose, landmark: Point, z_range: float, z_bearing: float) -> Innovation:
    x = [pose.x, pose.y, pose.theta]
    position = [landmark[0], landmark[1]]
    de_dx = bearing_range_jacobians(x, position)[0]
    # The factors differentiate the error z - h(x), hence the sign.
    return Innovation(
        bearing_range_error(x, position, z_range, z_bearing), [[-v for v in row] for row in de_dx]
    )


def correct(estimate: PoseEstimate, seen: list[Innovation], r: Vector) -> PoseEstimate:
    """EKF update with all measurements of one step at once. Every row of H is evaluated at
    the same prediction, so the order of the measurements does not matter. `r` holds the
    variances of range and bearing. The covariance is updated in Joseph form."""
    if not seen:
        return estimate
    p = estimate.covariance
    h = [row for one in seen for row in one.h]
    y = [v for one in seen for v in one.y]
    m = len(y)
    s = congruence(h, p)
    for i in range(m):
        s[i][i] += r[i % 2]
    low = cholesky(s)
    if low is None:  # cannot happen with r > 0 and a positive semidefinite covariance
        raise ValueError("the innovation covariance is not positive definite")
    gain: Matrix = []
    for i in range(3):  # K S = P H^T, one row of K at a time
        cross = [0.0] * m
        for j in range(m):
            for k in range(3):
                cross[j] += p[i][k] * h[j][k]
        gain.append(solve_cholesky(low, cross))
    step = [0.0, 0.0, 0.0]
    a = zeros(3, 3)
    for i in range(3):
        for j in range(m):
            step[i] += gain[i][j] * y[j]
        for k in range(3):
            total = 0.0
            for j in range(m):
                total += gain[i][j] * h[j][k]
            a[i][k] = (1.0 if i == k else 0.0) - total
    noise = zeros(m, m)
    for i in range(m):
        noise[i][i] = r[i % 2]
    kept = congruence(a, p)
    added = congruence(gain, noise)
    x = estimate.pose
    return PoseEstimate(
        Pose(x.x + step[0], x.y + step[1], wrap(x.theta + step[2])),
        [[kept[i][k] + added[i][k] for k in range(3)] for i in range(3)],
    )


def deviations(covariance: Matrix) -> tuple[list[float], float]:
    """Standard deviations of (x, y, theta) and the correlation of x with y (0 when one of
    them is known exactly). Together they fix the error ellipse of the position."""
    sd = [math.sqrt(covariance[i][i]) for i in range(3)]
    scale = sd[0] * sd[1]
    return sd, covariance[0][1] / scale if scale > 0.0 else 0.0
