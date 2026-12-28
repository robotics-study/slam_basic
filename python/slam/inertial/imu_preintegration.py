"""What preintegration trades: accuracy of the bias correction, and a factor that recovers
the biases from the poses of a few keyframes.

The increments, their covariance and the factor are in core/preintegration. C++ mirror:
slam/inertial/imu_preintegration.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.factors import diagonal
from ..core.least_squares import Matrix, Options, Residual, Result, Vector, optimize, zeros
from ..core.preintegration import (
    Preintegrated,
    corrected,
    imu_residual,
    inertial_variable,
    preintegrate,
    to_inertial,
)
from ..core.se3 import (
    multiply,
    rotate,
    so3_left_jacobian_inverse,
    so3_log,
    transpose,
)
from ..core.strapdown import ImuBias, ImuNoise, NavState
from ..core.types import ImuSample, Pose3, Vec3


@dataclass(frozen=True)
class Difference:
    """Distance between two increments: rotation (rad), position (m), velocity (m/s)."""

    rotation: float
    position: float
    velocity: float


def _norm(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def difference(a: NavState, b: NavState) -> Difference:
    return Difference(
        _norm(so3_log(multiply(transpose(a.r), b.r))),
        _norm((a.p[0] - b.p[0], a.p[1] - b.p[1], a.p[2] - b.p[2])),
        _norm((a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2])),
    )


@dataclass(frozen=True)
class Correction:
    """Error of the increment after the bias changed, against integrating again."""

    uncorrected: Difference
    first_order: Difference


def correction_error(
    samples: Sequence[ImuSample], pre: Preintegrated, bias: ImuBias, noise: ImuNoise
) -> Correction:
    exact = preintegrate(samples, bias, noise).increment
    return Correction(difference(pre.increment, exact), difference(corrected(pre, bias), exact))


def pose_residual(i: int, pose: Pose3, sigma_theta: float, sigma_position: float) -> Residual:
    """A measured pose of keyframe i, for instance from a camera."""
    angle, shift = 1.0 / (sigma_theta * sigma_theta), 1.0 / (sigma_position * sigma_position)

    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        nav, _ = to_inertial(x[0])
        turn = so3_log(multiply(transpose(pose.r), nav.r))
        shifted = rotate(
            transpose(pose.r),
            (nav.p[0] - pose.t[0], nav.p[1] - pose.t[1], nav.p[2] - pose.t[2]),
        )
        jacobian = zeros(6, 15)
        inverse = so3_left_jacobian_inverse((-turn[0], -turn[1], -turn[2]))
        back = transpose(pose.r)
        for r in range(3):
            for c in range(3):
                jacobian[r][c] = inverse[3 * r + c]
                jacobian[3 + r][3 + c] = back[3 * r + c]
        return [*turn, *shifted], [jacobian]

    return Residual((i,), diagonal(angle, angle, angle, shift, shift, shift), evaluate)


@dataclass(frozen=True)
class Smoothed:
    states: list[NavState]
    biases: list[ImuBias]
    result: Result


def smooth(
    segments: Sequence[Sequence[ImuSample]],
    poses: Sequence[Pose3],
    sigma_theta: float,
    sigma_position: float,
    noise: ImuNoise,
    gravity: Vec3,
) -> Smoothed:
    """Velocities and biases of the keyframes from their measured poses and the samples
    between them (segment k joins keyframes k and k + 1 and holds both end samples). The
    increments are formed once, with zero bias. At the start the velocities are finite
    differences of the poses and the biases are zero."""
    nav: list[NavState] = []
    for k, pose in enumerate(poses):
        a = min(k, len(poses) - 2)
        dt = segments[a][-1].stamp - segments[a][0].stamp
        p, q = poses[a].t, poses[a + 1].t
        v = ((q[0] - p[0]) / dt, (q[1] - p[1]) / dt, (q[2] - p[2]) / dt)
        nav.append(NavState(pose.r, pose.t, v))
    variables = [inertial_variable(x, ImuBias()) for x in nav]
    residuals = [pose_residual(k, p, sigma_theta, sigma_position) for k, p in enumerate(poses)]
    for k, samples in enumerate(segments):
        pre = preintegrate(samples, ImuBias(), noise)
        residuals.append(imu_residual(k, k + 1, pre, gravity))
    result = optimize(variables, residuals, Options(method="gn", step_tolerance=1e-6))
    found = [to_inertial(x) for x in result.state]
    return Smoothed([x for x, _ in found], [b for _, b in found], result)
