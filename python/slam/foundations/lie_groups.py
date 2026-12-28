"""Interpolation of rotations and first-order propagation of pose uncertainty, the
derivations of the page "Rotations, Poses and Lie Groups".

The group operations are in core/se3. This module adds what the page compares: a path
through Euler angles against the shortest one, and the covariance of a pose expressed in
the tangent space, which stays accurate where a Gaussian over (x, y, theta) does not
(Barfoot & Furgale, T-RO 30(3), 2014). C++ mirror: slam/foundations/lie_groups.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.least_squares import Matrix, Vector, cholesky, solve_lower, zeros
from ..core.linalg import congruence
from ..core.se3 import (
    adjoint,
    compose,
    from_rpy,
    inverse,
    multiply,
    se3_exp,
    se3_log,
    so3_exp,
    so3_log,
    transpose,
)
from ..core.types import Pose3, Rotation, Vec3

# Position of (x, y, heading) in the tangent vector (rho, phi).
PLANAR = (0, 1, 5)


def euler_interpolation(start: Vec3, end: Vec3, s: float) -> Rotation:
    """Interpolates roll, pitch and yaw (rad) separately."""
    return from_rpy(
        start[0] + s * (end[0] - start[0]),
        start[1] + s * (end[1] - start[1]),
        start[2] + s * (end[2] - start[2]),
    )


def geodesic(a: Rotation, b: Rotation, s: float) -> Rotation:
    """a Exp(s Log(a^T b)): the shortest path on SO(3), at constant angular velocity."""
    phi = so3_log(multiply(transpose(a), b))
    return multiply(a, so3_exp((s * phi[0], s * phi[1], s * phi[2])))


def angle_between(a: Rotation, b: Rotation) -> float:
    """Angle of the rotation a^T b, in [0, pi]."""
    x, y, z = so3_log(multiply(transpose(a), b))
    return math.sqrt(x * x + y * y + z * z)


@dataclass(frozen=True)
class UncertainPose:
    """T = mean Exp(xi) with xi ~ N(0, covariance). The perturbation xi = (rho, phi) acts
    on the right, so it is expressed in the body frame of the mean."""

    mean: Pose3
    covariance: Matrix


def perturb(mean: Pose3, xi: Vector) -> Pose3:
    return compose(mean, se3_exp((xi[0], xi[1], xi[2]), (xi[3], xi[4], xi[5])))


def error(mean: Pose3, pose: Pose3) -> Vector:
    """The xi with pose = mean Exp(xi)."""
    rho, phi = se3_log(compose(inverse(mean), pose))
    return [*rho, *phi]


def world_covariance(a: UncertainPose) -> Matrix:
    """Covariance of the same error written on the left, T = Exp(xi') mean."""
    return congruence(adjoint(a.mean), a.covariance)


def inverted(a: UncertainPose) -> UncertainPose:
    """T^-1 = Exp(-xi) mean^-1 = mean^-1 Exp(-Ad xi)."""
    return UncertainPose(inverse(a.mean), world_covariance(a))


def compound(a: UncertainPose, b: UncertainPose) -> UncertainPose:
    """a b for independent errors, to first order: the error of a is carried through b."""
    moved = congruence(adjoint(inverse(b.mean)), a.covariance)
    n = len(moved)
    total = [[moved[r][c] + b.covariance[r][c] for c in range(n)] for r in range(n)]
    return UncertainPose(compose(a.mean, b.mean), total)


def repeat(start: Pose3, step: UncertainPose, count: int) -> list[UncertainPose]:
    """Estimates after 0, 1, ..., count equal steps from an exactly known start."""
    out = [UncertainPose(start, zeros(6, 6))]
    for _ in range(count):
        out.append(compound(out[-1], step))
    return out


def planar(m: Matrix) -> Matrix:
    """The (x, y, heading) part of a 6x6 covariance of motion in the plane."""
    return [[m[r][c] for c in PLANAR] for r in PLANAR]


def squared_distance(e: Vector, covariance: Matrix) -> float:
    """Mahalanobis distance e^T covariance^-1 e; infinite for a singular covariance."""
    low = cholesky(covariance)
    if low is None:
        return math.inf
    total = 0.0
    for y in solve_lower(low, e):
        total += y * y
    return total
