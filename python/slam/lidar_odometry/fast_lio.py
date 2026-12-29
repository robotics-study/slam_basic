"""fast_lio: tightly coupled LiDAR-inertial odometry with an iterated error-state Kalman filter
(Xu & Zhang, FAST-LIO, RA-L 6(2), 2021).

Every sweep passes through four stages.

1. Forward propagation. The IMU samples of the sweep carry the state and its covariance to the
   end of the sweep (core/error_state).
2. Backward propagation. The same samples, integrated backwards from the propagated state,
   give the pose of the body at the time of every point, and the points are moved to the end
   of the sweep (core/deskew).
3. Iterated update. Every plane feature (core/lidar_features) is paired with the plane through
   its nearest map points, and the distances correct the state. The planes are searched again
   in every iteration. The solved system has the size of the state, however many features
   there are. This filter is core/lidar_inertial, which FAST-LIO2 uses as well.
4. Map update. The features are added to the map at the corrected pose, and the map keeps one
   point per voxel.

The start pose defines the world frame, so rotation and position start without uncertainty.
Velocity, biases and gravity have a prior. Edge features, which the paper also allows, are not
used.

motion = constant_velocity is the same registration without the IMU, for comparison: the
motion of the previous sweep predicts the pose and corrects the points, and `sigma_turn` and
`sigma_step` are the uncertainty of that prediction.
C++ mirror: slam/lidar_odometry/fast_lio.hpp.
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from ..core.alignment import Floats, moved
from ..core.deskew import constant_velocity, deskew, first_motion
from ..core.error_state import Belief
from ..core.estimator import Capability, Estimator
from ..core.kdtree import KdTree, voxel_filter
from ..core.lidar import Lidar, PointCloud
from ..core.lidar_features import extract
from ..core.lidar_inertial import LidarInertialFilter, diagonal
from ..core.params import ParamSet
from ..core.se3 import IDENTITY, compose, inverse, planar_pose, se3_exp, se3_log
from ..core.strapdown import ZERO
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Pose3, Step


class FastLio(Estimator):
    """The start pose and velocity are given and odometry is not read."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        get = params.get_float
        self._inertial = params.get_string("motion") == "imu"
        self._compensated = params.get_string("compensation") == "backward"
        self._assumed_cov = diagonal((get("sigma_turn"), get("sigma_step"), 0.0, 0.0, 0.0, 0.0))
        self._window = params.get_int("window")
        self._threshold = get("curvature")
        self._voxel = get("voxel")
        self._lidar: Lidar | None = None
        self._period = 0.0
        self._motion = Pose3(IDENTITY, ZERO)
        self._poses: list[Pose] = []
        # Read by tests and figures.
        self.filter: LidarInertialFilter | None = None
        self.map: Floats = np.empty((0, 3))

    @property
    def name(self) -> str:
        return "fast_lio"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LIDAR, Capability.IMU}

    def _begin(self) -> LidarInertialFilter:
        episode = self.episode
        assert episode is not None and episode.lidar is not None
        assert episode.tick is not None and episode.start is not None
        self._lidar = Lidar(episode.lidar, episode.tick)
        self._period = float(episode.lidar.every) * episode.tick
        self._motion = first_motion(episode.start, self._period)
        return LidarInertialFilter(self.params, episode.start)

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if self.filter is None:
            self.filter = self._begin()
        if self._inertial:
            self.filter.propagate(step.imu or ())
        if step.cloud is not None:
            assert self._lidar is not None
            self._add(self.filter, self._lidar.mount, self._lidar.decode(step.cloud))
        pose3 = self.filter.pose
        pose = planar_pose(pose3)
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.pose3_estimated(step.t, pose3)

    def _add(self, state: LidarInertialFilter, mount: Pose3, cloud: PointCloud) -> None:
        previous = state.pose
        if self._inertial:
            pose_at = state.end_sweep()
        else:
            state.belief = self._assumed(state.belief)
            pose_at = constant_velocity(self._motion, self._period)
        found = extract(cloud.points, cloud.ring, self._window, self._threshold, self._voxel)
        features = moved(mount, cloud.points[found.plane_targets])
        if self._compensated:
            features = deskew(features, cloud.offset[found.plane_targets], pose_at)
        if len(self.map):
            state.correct(features, KdTree(self.map))
        if not self._inertial:
            # Through the logarithm, because rounding errors in the rotation would otherwise be
            # fed back into the next prediction and grow exponentially.
            self._motion = se3_exp(*se3_log(compose(inverse(previous), state.pose)))
        grown = np.concatenate([self.map, moved(state.pose, features)])
        self.map = grown[voxel_filter(grown, self._voxel)]

    def _assumed(self, belief: Belief) -> Belief:
        """Repeat the previous motion instead of integrating the IMU."""
        state = belief.state
        pose = compose(Pose3(state.nav.r, state.nav.p), self._motion)
        state = replace(state, nav=replace(state.nav, r=pose.r, p=pose.t))
        return Belief(state, self._assumed_cov)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
