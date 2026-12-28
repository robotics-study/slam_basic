"""Spinning multi-ring LiDAR on a spline trajectory (spec/data_formats.md, "LiDAR 모델").

A scan is a range image: one integer per ray in firing order, 0 where nothing came back.
`Lidar` is what the data sheet says about the sensor and turns a range image into points;
algorithms share it. `LidarSimulator` fires every column from the pose at its own time, so
a scan taken while moving is distorted the way a real one is.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .rng import Stream, substream
from .se3 import compose, from_degrees
from .trajectory import Spline
from .types import LidarConfig
from .world import World


@dataclass(frozen=True, eq=False)
class PointCloud:
    """The returns of one scan in firing order. Every point is in the LiDAR frame at the
    time it was measured, `offset` seconds (<= 0) after the stamp of the step."""

    points: NDArray[np.float64]  # (n, 3)
    ring: NDArray[np.int64]
    offset: NDArray[np.float64]


class Lidar:
    """Geometry and timing of the sensor. `tick` is the time between steps."""

    def __init__(self, config: LidarConfig, tick: float) -> None:
        self.config = config
        self.mount = from_degrees(config.mount)  # T_body_lidar
        low, high = config.elevation_deg
        gaps = float(max(config.rings - 1, 1))
        elevations = [
            math.radians(low + float(i) * (high - low) / gaps) for i in range(config.rings)
        ]
        turns = [float(c) / float(config.columns) for c in range(config.columns)]
        azimuths = [-math.pi + 2.0 * math.pi * turn for turn in turns]
        # One row per ray, in firing order.
        self.directions = np.array([
            (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
            for az in azimuths for el in elevations
        ])
        period = float(config.every) * tick
        self.offsets = tuple(  # one per column
            float(c + 1 - config.columns) / float(config.columns) * period
            for c in range(config.columns)
        )

    def decode(self, cloud: Sequence[int]) -> PointCloud:
        counts = np.array(cloud, dtype=np.int64)
        hit = np.flatnonzero(counts)
        ranges = counts[hit].astype(np.float64) * self.config.resolution
        return PointCloud(
            points=ranges[:, None] * self.directions[hit],
            ring=hit % self.config.rings,
            offset=np.array(self.offsets)[hit // self.config.rings],
        )


class LidarSimulator:
    """Yields the scans. ``at(t)`` must be called once per scan in order, because every call
    advances the substream."""

    def __init__(self, config: LidarConfig, world: World, trajectory: Spline, seed: int) -> None:
        self._lidar = Lidar(config, trajectory.tick)
        self._world = world
        self._trajectory = trajectory
        self._rng = substream(seed, Stream.LIDAR)

    def at(self, t: int) -> tuple[int, ...] | None:
        """The scan whose sweep ends at step t; None when none does."""
        lidar, config = self._lidar, self._lidar.config
        if t == 0 or t % config.every != 0:
            return None
        stamp = self._trajectory.stamp(t)
        poses = [
            compose(self._trajectory.pose(stamp + offset), lidar.mount) for offset in lidar.offsets
        ]
        origins = np.repeat(np.array([p.t for p in poses]), config.rings, axis=0)
        r = np.repeat(np.array([p.r for p in poses]), config.rings, axis=0).T
        d = lidar.directions.T
        directions = np.stack(
            [r[3 * k] * d[0] + r[3 * k + 1] * d[1] + r[3 * k + 2] * d[2] for k in range(3)], axis=1
        )
        ranges = self._world.cast(origins, directions)
        noisy = ranges + self._rng.gaussians(len(ranges), config.sigma_range)
        seen = (config.range_min <= ranges) & (ranges <= config.range_max)
        counts = np.floor(np.where(seen, noisy, 0.0) / config.resolution + 0.5)
        return tuple(np.maximum(counts, 0.0).astype(np.int64).tolist())
