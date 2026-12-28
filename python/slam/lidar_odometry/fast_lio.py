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
   there are.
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

from dataclasses import dataclass, replace

import numpy as np

from ..core.alignment import Floats, moved, normal_equations, squared_errors
from ..core.deskew import PoseAt, backward_propagation, constant_velocity, deskew, first_motion
from ..core.error_state import (
    DIM,
    Belief,
    InertialState,
    Information,
    Update,
    iterated_update,
    propagate,
)
from ..core.estimator import Capability, Estimator
from ..core.kdtree import KdTree, voxel_filter
from ..core.least_squares import Matrix, Vector, zeros
from ..core.lidar import Lidar, PointCloud
from ..core.lidar_features import Neighborhood, extract, map_pairs
from ..core.linalg import congruence
from ..core.params import ParamSet
from ..core.se3 import IDENTITY, compose, inverse, planar_pose, se3_exp, se3_log
from ..core.strapdown import ZERO, ImuBias, ImuNoise, NavState
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, ImuSample, Pose, Pose3, Step


@dataclass(frozen=True)
class Observation:
    """H^T R^-1 H and H^T R^-1 r over (dtheta, dp), and the number of planes they come from."""

    lam: Matrix
    b: Vector
    planes: int


def observe(
    nav: NavState, features: Floats, tree: KdTree, near: Neighborhood, sigma: float,
    max_residual: float,
) -> Observation:
    """The distances of the features, seen from the pose of `nav`, to the planes of the map.
    `sigma` is their standard deviation; from `max_residual` on a feature is not used."""
    y = moved(Pose3(nav.r, nav.p), features)
    pairs = map_pairs(y, tree, line=False, near=near)
    y = y[pairs.who]
    e = y - pairs.q
    used = squared_errors(e, pairs.projector) < max_residual * max_residual
    count = int(np.count_nonzero(used))
    h, g = normal_equations(
        y[used] - np.array(nav.p), e[used], pairs.projector[used],
        np.full(count, 1.0 / (sigma * sigma)),
    )
    # normal_equations moves the points by (rho, phi) about the body: rho = dp, phi = R dtheta.
    r = nav.r
    turned = [[0.0, 0.0, 0.0, r[c], r[3 + c], r[6 + c]] for c in range(3)]
    shifted = [[1.0 if k == c else 0.0 for k in range(6)] for c in range(3)]
    by_error = turned + shifted
    b = [0.0] * 6
    for c in range(6):
        for k in range(6):
            b[c] -= by_error[c][k] * g[k]
    return Observation(congruence(by_error, h), b, count)


class FastLio(Estimator):
    """The start pose and velocity are given and odometry is not read."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        get = params.get_float
        self._inertial = params.get_string("motion") == "imu"
        self._compensated = params.get_string("compensation") == "backward"
        self._noise = ImuNoise(
            get("sigma_gyro"), get("sigma_accel"), get("sigma_gyro_walk"), get("sigma_accel_walk")
        )
        self._gravity = get("gravity")
        self._start_cov = _diagonal((
            0.0, 0.0, get("sigma_velocity"), get("sigma_gyro_bias"), get("sigma_accel_bias"),
            get("sigma_gravity"),
        ))
        self._assumed_cov = _diagonal((get("sigma_turn"), get("sigma_step"), 0.0, 0.0, 0.0, 0.0))
        self._window = params.get_int("window")
        self._threshold = get("curvature")
        thickness = get("plane_thickness")
        self._near = Neighborhood(
            params.get_int("neighbors"), get("neighbor_radius"), thickness * thickness
        )
        self._sigma = get("sigma_plane")
        self._max_residual = get("max_residual")
        self._iterations = params.get_int("iterations")
        self._tolerance = get("tolerance")
        self._voxel = get("voxel")
        self._lidar: Lidar | None = None
        self._period = 0.0
        self._motion = Pose3(IDENTITY, ZERO)
        self._samples: list[ImuSample] = []  # since the end of the previous sweep
        self._poses: list[Pose] = []
        # Results of the last step, read by tests and figures.
        self.belief: Belief | None = None
        self.map: Floats = np.empty((0, 3))
        self.last_update: Update | None = None
        self.planes = 0

    @property
    def name(self) -> str:
        return "fast_lio"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LIDAR, Capability.IMU}

    def _begin(self) -> None:
        episode = self.episode
        assert episode is not None and episode.lidar is not None
        assert episode.tick is not None and episode.start is not None
        start = episode.start
        self._lidar = Lidar(episode.lidar, episode.tick)
        self._period = float(episode.lidar.every) * episode.tick
        self._motion = first_motion(start, self._period)
        nav = NavState(start.pose.r, start.pose.t, start.velocity)
        self.belief = Belief(
            InertialState(nav, ImuBias(), (0.0, 0.0, -self._gravity)), self._start_cov
        )

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if step.t == 0:
            self._begin()
        if self._inertial:
            self._propagate(step.imu or ())
        if step.cloud is not None:
            assert self._lidar is not None
            self._add(self._lidar.mount, self._lidar.decode(step.cloud))
        pose3 = self._pose()
        pose = planar_pose(pose3)
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.pose3_estimated(step.t, pose3)

    def _pose(self) -> Pose3:
        assert self.belief is not None
        return Pose3(self.belief.state.nav.r, self.belief.state.nav.p)

    def _propagate(self, samples: tuple[ImuSample, ...]) -> None:
        assert self.belief is not None
        for sample in samples:
            if self._samples:
                self.belief = propagate(self.belief, self._samples[-1], sample, self._noise)
            self._samples.append(sample)

    def _during_sweep(self) -> PoseAt:
        """The motion during the sweep that has just ended, for the correction of its points."""
        if not self._inertial:
            return constant_velocity(self._motion, self._period)
        assert self.belief is not None
        x = self.belief.state
        return backward_propagation(self._samples, x.nav, x.bias, x.gravity)

    def _add(self, mount: Pose3, cloud: PointCloud) -> None:
        previous = self._pose()
        if not self._inertial:
            self._assume_constant_velocity()
        found = extract(cloud.points, cloud.ring, self._window, self._threshold, self._voxel)
        features = moved(mount, cloud.points[found.plane_targets])
        if self._compensated:
            features = deskew(features, cloud.offset[found.plane_targets], self._during_sweep())
        self._samples = self._samples[-1:]
        if len(self.map):
            self._correct(features)
        pose = self._pose()
        if not self._inertial:
            # Through the logarithm, because rounding errors in the rotation would otherwise be
            # fed back into the next prediction and grow exponentially.
            self._motion = se3_exp(*se3_log(compose(inverse(previous), pose)))
        grown = np.concatenate([self.map, moved(pose, features)])
        self.map = grown[voxel_filter(grown, self._voxel)]

    def _assume_constant_velocity(self) -> None:
        """Repeat the previous motion instead of integrating the IMU."""
        assert self.belief is not None
        state = self.belief.state
        pose = compose(self._pose(), self._motion)
        state = replace(state, nav=replace(state.nav, r=pose.r, p=pose.t))
        self.belief = Belief(state, self._assumed_cov)

    def _correct(self, features: Floats) -> None:
        assert self.belief is not None
        tree = KdTree(self.map)

        def measure(x: InertialState) -> Information:
            seen = observe(x.nav, features, tree, self._near, self._sigma, self._max_residual)
            self.planes = seen.planes
            info = Information(zeros(DIM, DIM), [0.0] * DIM)
            for r in range(6):
                info.b[r] = seen.b[r]
                info.lam[r][:6] = seen.lam[r]
            return info

        self.last_update = iterated_update(self.belief, measure, self._iterations, self._tolerance)
        self.belief = self.last_update.belief

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))


def _diagonal(sigmas: tuple[float, ...]) -> Matrix:
    """The covariance with the variance sigma^2 on the three axes of every part."""
    cov = zeros(DIM, DIM)
    for part, sigma in enumerate(sigmas):
        for i in range(3 * part, 3 * part + 3):
            cov[i][i] = sigma * sigma
    return cov
