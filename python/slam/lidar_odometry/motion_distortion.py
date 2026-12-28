"""Motion distortion of a LiDAR sweep: the error that is left after each way to correct it.

Let xi be the body velocity at the end of a sweep of length D and dxi its rate of change. A
return measured at the offset d (-D <= d <= 0) belongs at Exp(d xi + d^2/2 dxi) p in the body
frame at the end. A correction with the constant velocity xi' puts it at Exp(d xi') p, so to
the first order in the motion the error is

    (d (xi' - xi) - d^2/2 dxi) applied to p,    with (rho, phi) applied to p = rho + phi x p.

    none       xi' = 0                                        -d xi - d^2/2 dxi
    previous   the mean velocity of the sweep before          -d (d + 3 D) / 2 dxi
    current    the mean velocity of this sweep                -d (d + D) / 2 dxi

`gyro` takes the rotation from the angular rate and only the translation from the sweep before,
so dxi enters through the acceleration alone, and a gyroscope bias b left in the rate adds d b.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from ..core.alignment import Floats, moved
from ..core.deskew import PoseAt, constant_velocity, deskew, integrated_gyro
from ..core.lidar import Lidar, PointCloud
from ..core.se3 import IDENTITY, compose, inverse, rotate, transpose
from ..core.trajectory import MotionState, Spline
from ..core.types import ImuSample, Pose3, Vec3, Vec6

METHODS = ("none", "previous", "current", "gyro")


def coefficients(method: str, offset: float, period: float) -> tuple[float, float]:
    """Factors of xi and of dxi in the first-order error of a constant-velocity correction."""
    if method == "none":
        return -offset, -0.5 * offset * offset
    if method == "previous":
        return 0.0, -0.5 * offset * (offset + 3.0 * period)
    return 0.0, -0.5 * offset * (offset + period)


def body_velocity(state: MotionState) -> Vec6:
    """(v, w): the velocity in body axes and the angular rate."""
    v = rotate(transpose(state.pose.r), state.velocity)
    return (*v, *state.angular_rate)


def velocity_rate(trajectory: Spline, time: float, period: float) -> Vec6:
    """The mean rate of change of the body velocity during the sweep that ends at `time`."""
    a = body_velocity(trajectory.state(time - period))
    b = body_velocity(trajectory.state(time))
    return (
        (b[0] - a[0]) / period, (b[1] - a[1]) / period, (b[2] - a[2]) / period,
        (b[3] - a[3]) / period, (b[4] - a[4]) / period, (b[5] - a[5]) / period,
    )


def applied(xi: Vec6, p: Vec3) -> Vec3:
    """rho + phi x p."""
    return (
        xi[0] + xi[4] * p[2] - xi[5] * p[1],
        xi[1] + xi[5] * p[0] - xi[3] * p[2],
        xi[2] + xi[3] * p[1] - xi[4] * p[0],
    )


def true_pose(trajectory: Spline, time: float) -> PoseAt:
    """The pose at an offset in the body frame at `time`, known only in simulation."""
    back = inverse(trajectory.pose(time))
    return lambda offset: compose(back, trajectory.pose(time + offset))


def motion(trajectory: Spline, time: float, period: float) -> Pose3:
    """The true motion within `period` before `time`, which a perfect registration returns."""
    return inverse(true_pose(trajectory, time)(-period))


def correction(
    method: str, trajectory: Spline, time: float, period: float, samples: Sequence[ImuSample],
    bias: Vec3 = (0.0, 0.0, 0.0),
) -> PoseAt:
    """The correction of the sweep that ends at `time`, given the true motion of the sweep it
    takes its velocity from. `samples` cover the sweep, and `bias` is subtracted from them."""
    if method not in METHODS:
        raise ValueError(f"correction must be one of {', '.join(METHODS)}, not {method!r}")
    if method == "none":
        return lambda _offset: Pose3(IDENTITY, (0.0, 0.0, 0.0))
    if method == "current":
        return constant_velocity(motion(trajectory, time, period), period)
    previous = motion(trajectory, time - period, period)
    if method == "previous":
        return constant_velocity(previous, period)
    return integrated_gyro(samples, time, bias, previous, period)


@dataclass(frozen=True, eq=False)
class Corrected:
    points: Floats
    errors: Floats  # distance of every point from where it belongs
    rms: float


def corrected(points: Floats, cloud: PointCloud, pose_at: PoseAt, truth: PoseAt) -> Corrected:
    """Correct the returns `points` (body frame at their own time) and compare them with the
    correction by the true motion."""
    out = deskew(points, cloud.offset, pose_at)
    d = out - deskew(points, cloud.offset, truth)
    square = d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] + d[:, 2] * d[:, 2]
    mean = float(np.cumsum(square)[-1]) / float(len(square)) if len(square) else 0.0
    return Corrected(out, np.sqrt(square), math.sqrt(mean))


def body_points(lidar: Lidar, cloud: PointCloud) -> Floats:
    """The returns in the body frame, each at its own time."""
    return moved(lidar.mount, cloud.points)
