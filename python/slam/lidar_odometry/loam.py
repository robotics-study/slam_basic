"""loam: LiDAR odometry and mapping with edge and plane features (Zhang & Singh, LOAM, RSS
2014), and the ground-based variant of Shan & Englot (LeGO-LOAM, IROS 2018).

Every sweep passes through three stages.

1. Features (core/lidar_features). Every sector of a ring gives the points of largest
   curvature (edges) and of smallest curvature (planes).
2. Odometry, at the rate of the sweeps. An edge point is paired with a line through two edge
   points of the previous sweep that lie on different rings, a plane point with a plane
   through three points on two rings. The points are first corrected for the motion during
   the sweep, taken from the sweep before (distortion = predicted). With distortion = joint,
   as in the paper, the unknown motion Exp(xi) itself places a point measured at the fraction s
   of the sweep at Exp(s xi) p in the frame of the previous sweep.
3. Mapping, every `map_every` sweeps. The corrected features are aligned to the map: the line
   or plane is fitted to the five nearest map points. Then they are inserted into the map,
   which keeps one point per voxel.

Point-to-line and point-to-plane distances are e^T P e with the projectors P = I - u u^T and
P = n n^T, so both stages share the normal equations of core/alignment. Weights follow the
bisquare function.

variant = lego_loam labels ground returns first. Plane features then come from the ground and
edge features from the rest, and the odometry is solved in two steps: z, roll and pitch from
the ground, then x, y and yaw from the edges.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np

from ..core.alignment import (
    Floats,
    Ints,
    lengths,
    moved,
    normal_equations,
    outer,
    solve_determined,
    squared_errors,
    step_pose,
)
from ..core.deskew import constant_velocity, deskew, first_motion
from ..core.estimator import Capability, Estimator
from ..core.kdtree import KdTree, voxel_filter
from ..core.least_squares import Matrix, Vector
from ..core.lidar import Lidar, PointCloud
from ..core.lidar_features import Bools, Features, Pairs, extract, line_projector, map_pairs
from ..core.params import ParamSet
from ..core.se3 import IDENTITY, act, compose, inverse, multiply, planar_pose
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Pose3, Step, Vec3

STILL = Pose3(IDENTITY, (0.0, 0.0, 0.0))
# tan^2 of 10 degrees: the slope up to which two returns above each other are ground.
_GROUND_SLOPE = 0.031091204125763377
# Rings that may hold the second point of a line or the third point of a plane.
_RING_REACH = 2

X, Y, Z, ROLL, PITCH, YAW = range(6)


def ground_returns(points: Floats, ring: Ints, column: Ints, rings: int) -> Bools:
    """Returns below the sensor whose connection to the return one ring higher or lower in
    the same column rises by at most 10 degrees."""
    columns = int(np.max(column, initial=-1)) + 1
    at = np.full((columns, rings), -1, dtype=np.int64)
    at[column, ring] = np.arange(len(points))
    out = np.zeros(len(points), dtype=np.bool_)
    low, high = at[:, :-1].reshape(-1), at[:, 1:].reshape(-1)
    both = (low >= 0) & (high >= 0)
    low, high = low[both], high[both]
    d = points[high] - points[low]
    flat = d[:, 2] * d[:, 2] <= _GROUND_SLOPE * (d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1])
    flat &= points[high, 2] < 0.0
    out[low[flat]] = True
    out[high[flat]] = True
    return out


def _nearest_masked(y: Floats, targets: Floats, allowed: Bools) -> tuple[Ints, Floats]:
    """For every row of `y` the nearest target among the allowed ones; infinite distance when
    there is none."""
    d = y[:, None, :] - targets[None, :, :]
    square = d[..., 0] * d[..., 0] + d[..., 1] * d[..., 1] + d[..., 2] * d[..., 2]
    square = np.where(allowed, square, np.inf)
    best = np.argmin(square, axis=1)
    return best, square[np.arange(len(y)), best]


def line_pairs(y: Floats, targets: Floats, ring: Ints, tree: KdTree, d_max: float) -> Pairs:
    """Lines through the nearest edge point of the previous sweep and the nearest one on
    another ring close to it."""
    who, first = _within(tree, y, d_max)
    apart = np.abs(ring[None, :] - ring[first][:, None])
    second, square = _nearest_masked(y[who], targets, (apart > 0) & (apart <= _RING_REACH))
    good = square < np.inf
    who, first, second = who[good], first[good], second[good]
    return Pairs(who, targets[first], line_projector(targets[second] - targets[first]))


def plane_pairs(y: Floats, targets: Floats, ring: Ints, tree: KdTree, d_max: float) -> Pairs:
    """Planes through the nearest plane point of the previous sweep, the next one on its ring
    and the nearest one on another ring close to it."""
    who, first = _within(tree, y, d_max)
    apart = np.abs(ring[None, :] - ring[first][:, None])
    same = apart == 0
    same[np.arange(len(who)), first] = False
    second, square2 = _nearest_masked(y[who], targets, same)
    third, square3 = _nearest_masked(y[who], targets, (apart > 0) & (apart <= _RING_REACH))
    a = targets[second] - targets[first]
    b = targets[third] - targets[first]
    normal = np.stack([
        a[:, 1] * b[:, 2] - a[:, 2] * b[:, 1],
        a[:, 2] * b[:, 0] - a[:, 0] * b[:, 2],
        a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0],
    ], axis=1)
    size = lengths(normal)
    good = (square2 < np.inf) & (square3 < np.inf) & (size > 0.0)
    return Pairs(who[good], targets[first[good]], outer(normal[good] / size[good][:, None]))


def _within(tree: KdTree, y: Floats, d_max: float) -> tuple[Ints, Ints]:
    index, _ = tree.nearest(y, 1, d_max)
    who = np.flatnonzero(index[:, 0] >= 0)
    return who, index[who, 0]


@dataclass(frozen=True)
class Solver:
    """Settings of the iterations, the same in both stages."""

    sigma: tuple[float, float]  # standard deviation of the distance to a line, to a plane
    cutoff: float  # multiple of sigma from which the bisquare weight is zero
    min_information: float
    eps: float
    max_iterations: int


@dataclass(frozen=True)
class Solution:
    pose: Pose3
    poses: tuple[Pose3, ...]  # before every iteration
    pairs: tuple[int, int]  # lines and planes of the last iteration
    rank: int
    information: Matrix  # H of the last iteration, divided by its total weight


def _equations(
    clouds: Sequence[Floats], share: Sequence[Floats], found: Sequence[Pairs], solver: Solver,
    pivot: Vec3,
) -> tuple[Matrix, Vector, float]:
    """Sum the pairs of both kinds. A point measured at the share s of the sweep moves by s xi
    when the motion changes by xi, so its Jacobian is s J: H takes s^2, b takes s."""
    y = np.concatenate([cloud[p.who] for cloud, p in zip(clouds, found, strict=True)])
    s = np.concatenate([own[p.who] for own, p in zip(share, found, strict=True)])
    e = y - np.concatenate([p.q for p in found])
    projector = np.concatenate([p.projector for p in found])
    scale = np.concatenate([
        np.full(len(p.who), 1.0 / (sigma * sigma))
        for sigma, p in zip(solver.sigma, found, strict=True)
    ])
    near = 1.0 - scale * squared_errors(e, projector) / (solver.cutoff * solver.cutoff)
    weight = scale * np.where(near > 0.0, near * near, 0.0)
    weight = weight * s * s
    h, b = normal_equations(y - np.array(pivot), e / s[:, None], projector, weight)
    return h, b, float(np.cumsum(weight)[-1])


def _restricted(h: Matrix, b: Vector, free: Sequence[int], minimum: float) -> tuple[Vector, int]:
    """Solve for the components `free` of the step; the others are zero."""
    x, rank = solve_determined([[h[r][c] for c in free] for r in free], [b[r] for r in free],
                               minimum)
    out = [0.0] * 6
    for k, r in enumerate(free):
        out[r] = x[k]
    return out, rank


def _moved_about(pivot: Vec3, x: Vector, pose: Pose3) -> Pose3:
    """The pose after the step x, whose rotation is about the point `pivot`."""
    step = step_pose(x)
    t = act(step, (pose.t[0] - pivot[0], pose.t[1] - pivot[1], pose.t[2] - pivot[2]))
    return Pose3(multiply(step.r, pose.r), (t[0] + pivot[0], t[1] + pivot[1], t[2] + pivot[2]))


# Component groups of the two steps of LeGO-LOAM, with the kinds of pairs each one uses.
_ALL: tuple[tuple[tuple[int, ...], bool, bool], ...] = ((tuple(range(6)), True, True),)
_TWO_STEPS = (((Z, ROLL, PITCH), False, True), ((X, Y, YAW), True, False))


def align(
    start: Pose3,
    place: Callable[[Pose3], tuple[Floats, Floats]],
    pair: Callable[[Floats, bool], Pairs],
    share: tuple[Floats, Floats],
    solver: Solver,
    two_steps: bool = False,
) -> Solution:
    """Iterate from `start`. `place` maps the edge and the plane features with a pose, and
    `pair(y, line)` finds their lines or planes. Points are paired again in every iteration.
    A step rotates about the initial position: about a distant origin, a small rotation would
    move the points almost like a translation, and the two could not be told apart in H."""
    pose = start
    poses: list[Pose3] = []
    counts, rank, last = (0, 0), 0, [[0.0] * 6 for _ in range(6)]
    for free, use_lines, use_planes in _TWO_STEPS if two_steps else _ALL:
        for _ in range(solver.max_iterations):
            clouds = place(pose)
            found = [
                pair(clouds[k] if used else clouds[k][:0], k == 0)
                for k, used in enumerate((use_lines, use_planes))
            ]
            counts = (len(found[0].who), len(found[1].who))
            if counts[0] + counts[1] < len(free):
                break
            h, b, total = _equations(clouds, share, found, solver, start.t)
            if total == 0.0:
                break
            poses.append(pose)
            x, rank = _restricted(h, b, free, solver.min_information * total)
            last = [[v / total for v in row] for row in h]
            pose = _moved_about(start.t, x, pose)
            if max(abs(v) for v in x) <= solver.eps:
                break
    return Solution(pose, tuple(poses), counts, rank, last)


@dataclass(frozen=True, eq=False)
class Sweep:
    """A scan in the body frame, corrected to the end of the sweep, with its features."""

    points: Floats
    ring: Ints
    features: Features
    edge_tree: KdTree
    plane_tree: KdTree


class Loam(Estimator):
    """LiDAR odometry at the rate of the sweeps and mapping at a lower rate. The start pose is
    given and odometry is not read."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._lego = params.get_string("variant") == "lego_loam"
        self._joint = params.get_string("distortion") == "joint"
        self._window = params.get_int("window")
        self._threshold = params.get_float("curvature")
        self._d_max = params.get_float("d_max")
        self._map_every = params.get_int("map_every")
        self._voxel = (params.get_float("voxel_edge"), params.get_float("voxel_plane"))
        self._odometry_solver, self._map_solver = (
            Solver(
                (params.get_float("sigma_edge"), params.get_float("sigma_plane")),
                params.get_float("cutoff"), params.get_float(minimum),
                params.get_float("eps"), params.get_int("max_iterations"),
            )
            for minimum in ("min_information_odometry", "min_information_map")
        )
        self._lidar: Lidar | None = None
        self._period = 0.0
        self._motion = STILL
        self._odometry = STILL  # pose by odometry alone, in the frame of the start
        self._correction = STILL  # world pose of that frame, revised by the mapping
        self._previous: Sweep | None = None
        self._sweeps = 0
        self._map = (np.empty((0, 3)), np.empty((0, 3)))
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "loam"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LIDAR}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        episode = self.episode
        assert episode is not None and episode.lidar is not None
        assert episode.tick is not None and episode.start is not None
        if self._lidar is None:
            self._lidar = Lidar(episode.lidar, episode.tick)
            self._period = float(episode.lidar.every) * episode.tick
            self._correction = episode.start.pose
            self._motion = first_motion(episode.start, self._period)
        if step.cloud is not None:
            self._add(self._lidar.mount, self._lidar.decode(step.cloud))
        pose3 = compose(self._correction, self._odometry)
        pose = planar_pose(pose3)
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.pose3_estimated(step.t, pose3)

    def _add(self, mount: Pose3, cloud: PointCloud) -> None:
        assert self._lidar is not None
        rings, offsets = self._lidar.config.rings, np.array(self._lidar.offsets)
        ground = None
        if self._lego:
            column = np.searchsorted(offsets, cloud.offset)
            ground = ground_returns(cloud.points, cloud.ring, column, rings)
        features = extract(cloud.points, cloud.ring, self._window, self._threshold,
                           self._voxel[1], ground)
        points = moved(mount, cloud.points)
        if self._previous is not None:
            self._motion = self._odometry_step(self._previous, points, cloud.offset, features).pose
        # The first sweep has no predecessor and keeps the motion of the start velocity.
        self._odometry = compose(self._odometry, self._motion)
        corrected = deskew(points, cloud.offset, constant_velocity(self._motion, self._period))
        self._previous = Sweep(
            corrected, cloud.ring, features,
            KdTree(corrected[features.edge_targets]), KdTree(corrected[features.plane_targets]),
        )
        if self._sweeps % self._map_every == 0:
            self._mapping(corrected, features)
        self._sweeps += 1

    def _odometry_step(
        self, previous: Sweep, points: Floats, offset: Floats, features: Features
    ) -> Solution:
        rows = (features.edges, features.planes)
        share = tuple(
            1.0 + offset[own] / self._period if self._joint else np.ones(len(own)) for own in rows
        )
        targets = [
            (previous.points[own], previous.ring[own])
            for own in (previous.features.edge_targets, previous.features.plane_targets)
        ]

        def place(motion: Pose3) -> tuple[Floats, Floats]:
            pose_at = constant_velocity(motion if self._joint else self._motion, self._period)
            a, b = (moved(motion, deskew(points[own], offset[own], pose_at)) for own in rows)
            return a, b

        def pair(y: Floats, line: bool) -> Pairs:
            if line:
                return line_pairs(y, *targets[0], previous.edge_tree, self._d_max)
            return plane_pairs(y, *targets[1], previous.plane_tree, self._d_max)

        return align(self._motion, place, pair, (share[0], share[1]),
                     self._odometry_solver, self._lego)

    def _mapping(self, corrected: Floats, features: Features) -> None:
        pose = compose(self._correction, self._odometry)
        if len(self._map[0]) + len(self._map[1]):
            trees = [KdTree(part) for part in self._map]
            own = (corrected[features.edges], corrected[features.planes])
            pose = align(
                pose,
                lambda t: (moved(t, own[0]), moved(t, own[1])),
                lambda y, line: map_pairs(y, trees[0 if line else 1], line),
                (np.ones(len(own[0])), np.ones(len(own[1]))),
                self._map_solver,
            ).pose
            self._correction = compose(pose, inverse(self._odometry))
        new = [corrected[k] for k in (features.edge_targets, features.plane_targets)]
        grown = [np.concatenate([a, moved(pose, b)]) for a, b in zip(self._map, new, strict=True)]
        thinned = [part[voxel_filter(part, size)] for part, size in zip(grown, self._voxel,
                                                                         strict=True)]
        self._map = (thinned[0], thinned[1])

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
