"""Static 3D world of planes, boxes and poles (spec/data_formats.md, "3D world").

It answers one question: how far does a ray travel before it hits a surface? Rays come in
arrays, because a LiDAR casts thousands of them per scan. Only elementwise operations that
IEEE 754 rounds exactly are used, so every ray equals the scalar loop in C++ bit by bit.
"""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import NDArray

from .types import Box3, Plane, Pole, Vec3, WorldConfig

Array = NDArray[np.float64]


class World:
    def __init__(self, config: WorldConfig) -> None:
        self._config = config

    def cast(self, origins: Array, directions: Array) -> Array:
        """Distance to the nearest surface along each unit direction, inf for none.
        Both arguments have one row (x, y, z) per ray."""
        o, d = origins.T, directions.T
        nearest = np.full(o.shape[1], np.inf)
        # A ray parallel to a surface divides by zero; the comparisons then reject it.
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            for plane in self._config.planes:
                _keep_nearer(nearest, _plane(plane, o, d))
            for box in self._config.boxes:
                _keep_nearer(nearest, _box(box, o, d))
            for pole in self._config.poles:
                _keep_nearer(nearest, _pole(pole, o, d))
        return nearest

    def blocked(self, eye: Vec3, point: Vec3) -> bool:
        """Does a surface lie between the eye and the point?"""
        dx, dy, dz = point[0] - eye[0], point[1] - eye[1], point[2] - eye[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        direction = np.array([[dx / dist, dy / dist, dz / dist]])
        return bool(self.cast(np.array([eye]), direction)[0] < dist)


def _keep_nearer(nearest: Array, r: Array) -> None:
    better = (r > 0.0) & (r < nearest)
    nearest[better] = r[better]


def _plane(plane: Plane, o: Array, d: Array) -> Array:
    nx, ny, nz = plane.normal
    along = nx * d[0] + ny * d[1] + nz * d[2]
    return (plane.offset - (nx * o[0] + ny * o[1] + nz * o[2])) / along


def _box(box: Box3, o: Array, d: Array) -> Array:
    near = np.full(o.shape[1], -np.inf)
    far = np.full(o.shape[1], np.inf)
    for k in range(3):
        a = (box.low[k] - o[k]) / d[k]
        b = (box.high[k] - o[k]) / d[k]
        inside = (box.low[k] <= o[k]) & (o[k] <= box.high[k])
        parallel = d[k] == 0.0
        enter = np.where(parallel, np.where(inside, -np.inf, np.inf), np.where(a < b, a, b))
        leave = np.where(parallel, np.inf, np.where(a < b, b, a))
        near = np.where(enter > near, enter, near)
        far = np.where(leave < far, leave, far)
    return np.where(near <= far, near, np.inf)


def _pole(pole: Pole, o: Array, d: Array) -> Array:
    x = o[0] - pole.x
    y = o[1] - pole.y
    a = d[0] * d[0] + d[1] * d[1]
    b = x * d[0] + y * d[1]
    q = x * x + y * y - pole.radius * pole.radius
    r = (-b - np.sqrt(b * b - a * q)) / a
    z = o[2] + r * d[2]
    return np.where((pole.z_min <= z) & (z <= pole.z_max), r, np.inf)
