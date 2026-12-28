"""A smooth body trajectory in SE(3) with a time axis (spec/data_formats.md, "spline
trajectory").

Mirrors the C++ `core/trajectory.hpp`. A uniform cubic B-spline over the six coordinates
(x, y, z, roll, pitch, yaw) is twice continuously differentiable, so velocity, acceleration
and angular rate exist everywhere and are evaluated in closed form. The map from the three
angles and their rates to rotation and body rate has no singularity; only its inverse has.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from .geometry import wrap
from .se3 import body_rate, from_rpy
from .types import Pose, Pose3, SplineConfig, Vec3, Vec6

# The time a whole number of ticks may exceed the spline by through rounding, in ticks.
_ROUNDING = 1e-9


@dataclass(frozen=True)
class MotionState:
    """The body at one instant: pose, velocity and acceleration in world axes, angular rate
    in body axes."""

    pose: Pose3
    velocity: Vec3
    acceleration: Vec3
    angular_rate: Vec3


def _basis(u: float) -> Vec3:
    """Weights of c0, c2 and c3. That of c1 is one minus their sum."""
    v = 1.0 - u
    return (
        v * v * v / 6.0,
        (((-3.0 * u + 3.0) * u + 3.0) * u + 1.0) / 6.0,
        u * u * u / 6.0,
    )


def _basis_rate(u: float) -> Vec3:
    v = 1.0 - u
    return (-0.5 * (v * v), (-1.5 * u + 1.0) * u + 0.5, 0.5 * (u * u))


def _basis_curvature(u: float) -> Vec3:
    return (1.0 - u, 1.0 - 3.0 * u, u)


class Spline:
    """The trajectory of a `spline:` block. Times run from 0 to `duration` seconds."""

    def __init__(self, config: SplineConfig) -> None:
        self._knot = config.knot
        self._tick = config.tick
        self._control: list[Vec6] = [
            (x, y, z, math.radians(roll), math.radians(pitch), math.radians(yaw))
            for x, y, z, roll, pitch, yaw in config.control
        ]
        self.duration = float(len(config.control) - 3) * config.knot
        # Steps 0 .. last; both ends count.
        self.steps = math.floor(self.duration / config.tick + _ROUNDING) + 1

    @property
    def tick(self) -> float:
        return self._tick

    def stamp(self, t: int) -> float:
        """Time of step t."""
        return float(t) * self._tick

    def pose(self, time: float) -> Pose3:
        x, y, z, roll, pitch, yaw = self._blend(time, _basis, about=True)
        return Pose3(from_rpy(roll, pitch, yaw), (x, y, z))

    def planar_pose(self, time: float) -> Pose:
        """The pose seen from above: (x, y, yaw)."""
        x, y, _, _, _, yaw = self._blend(time, _basis, about=True)
        return Pose(x, y, wrap(yaw))

    def state(self, time: float) -> MotionState:
        x, y, z, roll, pitch, yaw = self._blend(time, _basis, about=True)
        rate = [value / self._knot for value in self._blend(time, _basis_rate)]
        square = self._knot * self._knot
        curvature = [value / square for value in self._blend(time, _basis_curvature)]
        return MotionState(
            pose=Pose3(from_rpy(roll, pitch, yaw), (x, y, z)),
            velocity=(rate[0], rate[1], rate[2]),
            acceleration=(curvature[0], curvature[1], curvature[2]),
            angular_rate=body_rate(roll, pitch, (rate[3], rate[4], rate[5])),
        )

    def _blend(self, time: float, basis: Callable[[float], Vec3], about: bool = False) -> Vec6:
        """The six coordinates weighted by `basis`. Only differences to c1 enter, so four
        equal control points give exactly their value, and exactly zero derivatives; `about`
        adds the value of c1 itself."""
        s = time / self._knot
        i = min(math.floor(s), len(self._control) - 4)
        w0, w2, w3 = basis(s - float(i))
        c0, c1, c2, c3 = self._control[i : i + 4]

        def coordinate(k: int) -> float:
            offset = w0 * (c0[k] - c1[k]) + w2 * (c2[k] - c1[k]) + w3 * (c3[k] - c1[k])
            return c1[k] + offset if about else offset

        return (
            coordinate(0), coordinate(1), coordinate(2),
            coordinate(3), coordinate(4), coordinate(5),
        )
