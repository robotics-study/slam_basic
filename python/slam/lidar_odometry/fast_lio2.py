"""fast_lio2: LiDAR-inertial odometry that registers raw points to a map in an incremental k-d
tree (Xu, Cai, He, Lin & Zhang, FAST-LIO2, T-RO 38(4), 2022).

The filter is the one of fast_lio (core/lidar_inertial): forward propagation of the IMU samples,
backward propagation for the points, and the iterated update with point-to-plane distances. Two
things differ.

1. Points. No features are selected. One of every `stride` returns is used as it is, so that
   returns on edges and in vegetation, which a feature selection drops, contribute as well.
2. Map. The points are kept in an ikd-Tree (core/ikdtree). A new point enters only if it is
   nearest to the center of its cube of edge `resolution`. The map covers a cube of edge
   `map_side`. When the ball around the LiDAR that holds everything it can measure, enlarged by
   the factor `relaxation`, touches a side of that cube, the cube moves away from this side and
   the points it leaves behind are deleted.

The extrinsic pose of the LiDAR, which the paper estimates with the state, is given here.
C++ mirror: slam/lidar_odometry/fast_lio2.hpp.
"""

from __future__ import annotations

import numpy as np

from ..core.alignment import Floats, moved
from ..core.deskew import deskew
from ..core.estimator import Capability, Estimator
from ..core.ikdtree import IkdTree
from ..core.lidar import Lidar, PointCloud
from ..core.lidar_inertial import LidarInertialFilter
from ..core.params import ParamSet
from ..core.se3 import act, planar_pose
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Pose3, Step, Vec3


class MapRegion:
    """The cube of the world that the map covers."""

    def __init__(self, center: Vec3, side: float, reach: float, relaxation: float) -> None:
        if side <= 2.0 * relaxation * reach:
            raise ValueError("map_side must exceed 2 * relaxation * range_max")
        self._ball = relaxation * reach
        self._shift = (relaxation - 1.0) * reach
        half = 0.5 * side
        self.low = [c - half for c in center]
        self.high = [c + half for c in center]

    def follow(self, center: Vec3) -> list[tuple[Vec3, Vec3]]:
        """Move the cube along every axis on which the ball around `center` touches a side.
        Returns the boxes that are no longer covered."""
        left: list[tuple[Vec3, Vec3]] = []
        for k in range(3):
            low, high = list(self.low), list(self.high)
            if center[k] - self.low[k] <= self._ball:
                self.low[k] -= self._shift
                self.high[k] -= self._shift
                low[k] = self.high[k]
            elif self.high[k] - center[k] <= self._ball:
                self.low[k] += self._shift
                self.high[k] += self._shift
                high[k] = self.low[k]
            else:
                continue
            left.append(((low[0], low[1], low[2]), (high[0], high[1], high[2])))
        return left


class FastLio2(Estimator):
    """The start pose and velocity are given and odometry is not read."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._stride = params.get_int("stride")
        self._resolution = params.get_float("resolution")
        self._lidar: Lidar | None = None
        self._poses: list[Pose] = []
        # Read by tests and figures.
        self.filter: LidarInertialFilter | None = None
        self.region: MapRegion | None = None
        self.tree = IkdTree((), params.get_float("balance"), params.get_float("deletion"))

    @property
    def name(self) -> str:
        return "fast_lio2"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LIDAR, Capability.IMU}

    @property
    def map(self) -> Floats:
        return self.tree.points[self.tree.slots()]

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        episode = self.episode
        assert episode is not None and episode.lidar is not None
        assert episode.tick is not None and episode.start is not None
        if self.filter is None or self._lidar is None or self.region is None:
            self.filter = LidarInertialFilter(self.params, episode.start)
            self._lidar = Lidar(episode.lidar, episode.tick)
            self.region = MapRegion(
                self._center(self.filter.pose, self._lidar), self.params.get_float("map_side"),
                episode.lidar.range_max, self.params.get_float("relaxation"),
            )
        self.filter.propagate(step.imu or ())
        if step.cloud is not None:
            for low, high in self.region.follow(self._center(self.filter.pose, self._lidar)):
                self.tree.delete_box(low, high)
            self._add(self.filter, self._lidar.mount, self._lidar.decode(step.cloud))
        pose3 = self.filter.pose
        pose = planar_pose(pose3)
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.pose3_estimated(step.t, pose3)

    @staticmethod
    def _center(pose: Pose3, lidar: Lidar) -> Vec3:
        return act(pose, lidar.mount.t)

    def _add(self, state: LidarInertialFilter, mount: Pose3, cloud: PointCloud) -> None:
        points = moved(mount, cloud.points[:: self._stride])
        points = deskew(points, cloud.offset[:: self._stride], state.end_sweep())
        if len(self.tree):
            state.correct(points, self.tree)
        for x, y, z in moved(state.pose, points).tolist():
            self.tree.insert_downsampled((x, y, z), self._resolution)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
