"""gicp: Generalized ICP (Segal, Haehnel & Thrun, RSS 2009) between consecutive LiDAR scans,
with point-to-point and point-to-plane ICP as special cases of the same residual.

A source point a and its nearest target point b are both measured with covariances C_A and
C_B that describe the surface around them. Under the pose T the difference e = T a - b has
covariance C_B + R C_A R^T, so the maximum likelihood pose minimizes

    sum e^T M e,    M = (C_B + R C_A R^T)^-1.

    point_to_point   M = I / sigma^2           (Besl & McKay 1992)
    point_to_plane   M = n n^T / sigma^2       (Chen & Medioni 1992), n the target normal
    gicp             C = I - (1 - sigma^2) n n^T: variance sigma^2 along the normal and
                     1 m^2 inside the surface, for both points

Every iteration pairs the points under the current pose, freezes M, and takes one
Gauss-Newton step on T <- Exp(xi) T. M depends on R through the source covariance; its
derivative and the log-determinant of the likelihood are left out, as in the paper.

The estimator aligns every scan to the previous one. The motion found for the previous pair
is the initial value. Points are used where the sensor measured them: the motion during the
sweep is not corrected here.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.alignment import (
    Floats,
    moved,
    normal_equations,
    outer,
    shapes,
    solve_determined,
    squared_errors,
    step_pose,
    symmetric_inverse,
    turned,
)
from ..core.deskew import first_motion
from ..core.estimator import Capability, Estimator
from ..core.kdtree import KdTree
from ..core.least_squares import Matrix
from ..core.lidar import Lidar
from ..core.params import ParamSet
from ..core.robust_loss import cauchy
from ..core.se3 import IDENTITY, compose, planar_pose
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Pose3, Step

_IDENTITY = np.array([[1.0, 0.0, 0.0, 1.0, 0.0, 1.0]])
STILL = Pose3(IDENTITY, (0.0, 0.0, 0.0))


class Surface:
    """A point cloud with the unit normal of the surface at every point: the direction in
    which the `neighbors` nearest points, itself included, spread least."""

    def __init__(self, points: Floats, neighbors: int) -> None:
        self.points = points
        self.tree = KdTree(points)
        index, _ = self.tree.nearest(points, min(neighbors, len(points)))
        self.normals = shapes(points, index).axes[:, 2]


@dataclass(frozen=True)
class Settings:
    residual: str = "gicp"  # "point_to_point" | "point_to_plane" | "gicp"
    sigma: float = 0.03
    d_max: float = 1.0
    threshold: float = 0.0  # of the Cauchy loss in units of e^T M e; 0 = squared errors
    min_information: float = 0.0
    eps: float = 1e-6
    max_iterations: int = 30


@dataclass(frozen=True)
class Iteration:
    """One linearization at `pose`."""

    pose: Pose3
    cost: float  # sum of the weighted squared errors
    pairs: int
    information: Matrix  # H of the step
    rank: int  # directions the step used


@dataclass(frozen=True)
class Alignment:
    pose: Pose3
    history: tuple[Iteration, ...]


def information(kind: str, sigma: float, pose: Pose3, na: Floats, nb: Floats) -> Floats:
    """M for every pair, from the normals of the source (own frame) and of the target."""
    if kind == "point_to_point":
        return np.repeat(_IDENTITY / (sigma * sigma), len(nb), axis=0)
    if kind == "point_to_plane":
        return outer(nb) / (sigma * sigma)
    flat = 1.0 - sigma * sigma
    return symmetric_inverse(2.0 * _IDENTITY - flat * (outer(nb) + outer(turned(pose, na))))


def align(source: Floats, normals: Floats, target: Surface, start: Pose3, s: Settings) -> Alignment:
    """The pose of the source frame in the target frame. Fewer than six pairs leave the pose
    where it is."""
    pose = start
    history: list[Iteration] = []
    for _ in range(s.max_iterations):
        y = moved(pose, source)
        index, _distance = target.tree.nearest(y, 1, s.d_max)
        kept = np.flatnonzero(index[:, 0] >= 0)
        if len(kept) < 6:
            break
        paired = index[kept, 0]
        y = y[kept]
        e = y - target.points[paired]
        m = information(s.residual, s.sigma, pose, normals[kept], target.normals[paired])
        square = squared_errors(e, m)
        weight = np.ones(len(y))
        if s.threshold > 0.0:
            weight = np.array([cauchy(chi2, s.threshold) for chi2 in square.tolist()])
        h, b = normal_equations(y, e, m, weight)
        # The cost and the total weight, in row order like every other sum.
        cost, total = np.cumsum(np.stack([weight * square, weight], axis=1), axis=0)[-1].tolist()
        x, rank = solve_determined(h, b, s.min_information * total / (s.sigma * s.sigma))
        history.append(Iteration(pose, cost, len(y), h, rank))
        pose = compose(step_pose(x), pose)
        if max(abs(v) for v in x) <= s.eps:
            break
    return Alignment(pose, tuple(history))


class Gicp(Estimator):
    """Scan-to-scan registration of a spinning LiDAR. The start pose is given, as for every
    estimator of this section, and odometry is not read."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._settings = Settings(
            residual=params.get_string("residual"),
            sigma=params.get_float("sigma"),
            d_max=params.get_float("d_max"),
            threshold=params.get_float("threshold"),
            min_information=params.get_float("min_information"),
            eps=params.get_float("eps"),
            max_iterations=params.get_int("max_iterations"),
        )
        self._neighbors = params.get_int("neighbors")
        self._stride = params.get_int("stride")
        self._lidar: Lidar | None = None
        self._pose = STILL
        self._motion = STILL
        self._previous: Surface | None = None
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "gicp"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LIDAR}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        episode = self.episode
        assert episode is not None and episode.lidar is not None
        assert episode.tick is not None and episode.start is not None
        if self._lidar is None:
            self._lidar = Lidar(episode.lidar, episode.tick)
            self._pose = episode.start.pose
            self._motion = first_motion(episode.start, float(episode.lidar.every) * episode.tick)
        if step.cloud is not None:
            points = moved(self._lidar.mount, self._lidar.decode(step.cloud).points)
            scan = Surface(points, self._neighbors)
            if self._previous is not None:
                self._motion = align(
                    points[:: self._stride], scan.normals[:: self._stride],
                    self._previous, self._motion, self._settings,
                ).pose
            # The first scan has no predecessor and keeps the motion of the start velocity.
            self._pose = compose(self._pose, self._motion)
            self._previous = scan
        pose = planar_pose(self._pose)
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.pose3_estimated(step.t, self._pose)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
