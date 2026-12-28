"""Motion of a sensor during one sweep, and the correction of a point cloud for it.

Mirrors the C++ `core/deskew.hpp`. A spinning LiDAR measures every point at its own time:
`offset` seconds (<= 0) after the end of the sweep. A `PoseAt` gives the pose of the body at
an offset in the body frame at the end of the sweep, so that applying it moves a point to
where the sensor would have seen it at the end.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence

import numpy as np
from numpy.typing import NDArray

from .alignment import Floats, moved
from .se3 import IDENTITY, inverse, multiply, se3_exp, se3_log, so3_exp
from .types import ImuSample, Pose3, Rotation, Vec3

PoseAt = Callable[[float], Pose3]


def deskew(points: Floats, offset: NDArray[np.float64], pose_at: PoseAt) -> Floats:
    """The points, given in the body frame at their own time, in the body frame at the end of
    the sweep. Points of equal offset must be adjacent, as in firing order."""
    out = np.empty_like(points)
    starts = [0, *(np.flatnonzero(offset[1:] != offset[:-1]) + 1).tolist(), len(points)]
    for a, b in zip(starts, starts[1:], strict=False):
        if a < b:
            out[a:b] = moved(pose_at(float(offset[a])), points[a:b])
    return out


def constant_velocity(motion: Pose3, period: float) -> PoseAt:
    """The pose under the constant body velocity that takes the body through `motion` (its
    new pose in its old frame) within `period`: Exp(offset / period Log(motion))."""
    rho, phi = se3_log(motion)

    def pose_at(offset: float) -> Pose3:
        s = offset / period
        return se3_exp((s * rho[0], s * rho[1], s * rho[2]), (s * phi[0], s * phi[1], s * phi[2]))

    return pose_at


def integrated_gyro(
    samples: Sequence[ImuSample], stamp: float, bias: Vec3, motion: Pose3, period: float
) -> PoseAt:
    """The rotation integrated backwards from the angular rate, and the translation at the
    constant velocity of `motion`.

    `samples` cover the sweep: the last one at `stamp`, its end. Between two samples the
    rate is the mean of both, minus the bias; before the first sample it is that of the
    first."""
    back = inverse(motion).t  # the old origin in the new frame, reached at -period
    velocity = (-back[0] / period, -back[1] / period, -back[2] / period)
    # Rate and time of every interval, latest first, and the rotation at its later end.
    rates: list[Vec3] = []
    ends: list[float] = []
    rotations: list[Rotation] = []
    turn = IDENTITY
    for k in range(len(samples) - 1, -1, -1):
        later = samples[k].gyro
        earlier = samples[k - 1].gyro if k > 0 else later
        rate = (
            0.5 * (later[0] + earlier[0]) - bias[0],
            0.5 * (later[1] + earlier[1]) - bias[1],
            0.5 * (later[2] + earlier[2]) - bias[2],
        )
        rates.append(rate)
        ends.append(samples[k].stamp - stamp)
        rotations.append(turn)
        if k > 0:
            turn = multiply(turn, _turned_by(rate, samples[k - 1].stamp - samples[k].stamp))

    def pose_at(offset: float) -> Pose3:
        k = 0
        while k + 1 < len(ends) and offset <= ends[k + 1]:
            k += 1
        r = multiply(rotations[k], _turned_by(rates[k], offset - ends[k]))
        return Pose3(r, (offset * velocity[0], offset * velocity[1], offset * velocity[2]))

    return pose_at


def _turned_by(rate: Vec3, dt: float) -> Rotation:
    return so3_exp((rate[0] * dt, rate[1] * dt, rate[2] * dt))
