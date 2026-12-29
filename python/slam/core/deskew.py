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
from .se3 import IDENTITY, inverse, multiply, rotate, se3_exp, se3_log, so3_exp, transpose
from .strapdown import ImuBias, NavState, advance, unbiased_mean
from .types import ImuSample, Pose3, Rotation, StartState, Vec3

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


def first_motion(start: StartState, period: float) -> Pose3:
    """The motion within `period` when the body keeps the velocity and the angular rate it starts
    with, both in body axes."""
    v, w = rotate(transpose(start.pose.r), start.velocity), start.angular_rate
    return se3_exp((period * v[0], period * v[1], period * v[2]),
                   (period * w[0], period * w[1], period * w[2]))


def integrated_gyro(
    samples: Sequence[ImuSample], stamp: float, bias: Vec3, previous: Pose3, period: float
) -> PoseAt:
    """The rotation integrated backwards from the angular rate, and a translation whose
    velocity keeps the direction and the size it had in the world during `previous`, the motion
    of the sweep before.

    `samples` cover the sweep: the last one at `stamp`, its end. Between two samples the
    rate is the mean of both, minus the bias; before the first sample it is that of the
    first."""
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

    def rotation_at(offset: float) -> Rotation:
        k = _interval(ends, offset)
        return multiply(rotations[k], _turned_by(rates[k], offset - ends[k]))

    # Displacement over -period in the frame at the start of this sweep, then in the frame at
    # its end.
    back = rotate(rotation_at(-period), inverse(previous).t)

    def pose_at(offset: float) -> Pose3:
        s = -offset / period
        return Pose3(rotation_at(offset), (s * back[0], s * back[1], s * back[2]))

    return pose_at


def backward_propagation(
    samples: Sequence[ImuSample], end: NavState, bias: ImuBias, gravity: Vec3
) -> PoseAt:
    """The pose from the strapdown integration run backwards from the state `end` at the end
    of the sweep (Xu & Zhang, RA-L 6(2), 2021, Sec. III-C).

    `samples` cover the sweep, the last one at its end. Every interval uses the mean of its two
    samples, as the forward integration does, so at a sample the result is the state that the
    forward integration passed through. Before the first sample its reading is kept."""
    back = transpose(end.r)
    pull = rotate(back, gravity)
    # Motion of every interval, latest first, its later end and the state there.
    motions: list[tuple[Vec3, Vec3]] = []
    ends: list[float] = []
    states: list[NavState] = []
    state = NavState(v=rotate(back, end.v))
    for k in range(len(samples) - 1, -1, -1):
        motions.append(unbiased_mean(samples[max(k - 1, 0)], samples[k], bias))
        ends.append(samples[k].stamp - samples[-1].stamp)
        states.append(state)
        if k > 0:
            state = advance(state, *motions[-1], pull, samples[k - 1].stamp - samples[k].stamp)

    def pose_at(offset: float) -> Pose3:
        k = _interval(ends, offset)
        at = advance(states[k], *motions[k], pull, offset - ends[k])
        return Pose3(at.r, at.p)

    return pose_at


def _interval(ends: list[float], offset: float) -> int:
    """The interval that holds `offset`, given the later end of every interval, latest first."""
    k = 0
    while k + 1 < len(ends) and offset <= ends[k + 1]:
        k += 1
    return k


def _turned_by(rate: Vec3, dt: float) -> Rotation:
    return so3_exp((rate[0] * dt, rate[1] * dt, rate[2] * dt))
