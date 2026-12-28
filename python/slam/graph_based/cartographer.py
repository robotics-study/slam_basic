"""cartographer — the 2D system of Hess, Kohler, Rapp & Andor (ICRA 2016), reduced to its core.

- LOCAL: the odometry predicts the pose, and least squares aligns the scan with the older of
  the two active submaps. The scan is then inserted into both. A submap starts every
  `submap_scans` scans and is finished after twice as many, so neighbors share half of
  their scans.
- LOOP CLOSURE: every scan is searched in the finished submaps that have a scan nearby and
  were left at least `loop_min_gap` scans ago. Branch and bound finds the best pose in the
  window, a match above `min_score` is refined by the least squares of the front end and
  becomes an edge.
- GLOBAL: the pose graph has one node per scan. An edge joins a scan with the first scan of a
  submap, whose pose is the frame of that submap. The loss of the loop closures is Huber.

Until the end the reported poses are those of the front end. `finalize` solves the graph and
draws the map again with the corrected poses.
"""

from __future__ import annotations

import math

import numpy as np

from ..core.estimator import Capability, Estimator
from ..core.factors import pose_information
from ..core.geometry import pose_compose, pose_minus
from ..core.least_squares import Options
from ..core.occupancy import add_scan
from ..core.params import ParamSet
from ..core.pose_graph import PoseGraph
from ..core.robust_loss import huber
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, LogOddsGrid, Point, Pose, Step, Twist
from .branch_and_bound import Match, ScorePyramid, Window, search
from .submap import Submap, log_odds, match


class Cartographer(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._start = Pose(
            params.get_float("x0"),
            params.get_float("y0"),
            math.radians(params.get_float("theta_deg")),
        )
        self._prior = pose_information(
            params.get_float("sigma_xy"), params.get_float("sigma_theta")
        )
        self._match_sigma = params.get_float("match_sigma")
        self._resolution = params.get_float("resolution")
        self._half_extent = params.get_float("submap_half_extent")
        self._submap_scans = params.get_int("submap_scans")
        self._hit = log_odds(params.get_float("p_hit"))
        self._miss = log_odds(params.get_float("p_miss"))
        self._close_loops = params.get_bool("close_loops")
        self._radius = params.get_float("loop_radius")
        self._min_gap = params.get_int("loop_min_gap")
        self._window = Window(
            params.get_float("window_xy"), params.get_float("window_theta"), self._resolution
        )
        self._depth = params.get_int("branch_depth")
        self._min_score = params.get_float("min_score")
        self._huber = params.get_float("huber_threshold")
        self._graph = PoseGraph(
            self._start,
            pose_information(
                params.get_float("submap_sigma_xy"), params.get_float("submap_sigma_theta")
            ),
            pose_information(
                params.get_float("loop_sigma_xy"), params.get_float("loop_sigma_theta")
            ),
        )
        self._options = Options(
            max_iterations=params.get_int("max_iterations"),
            step_tolerance=params.get_float("step_tolerance"),
        )
        self._active: list[Submap] = []
        self._finished: list[tuple[Submap, ScorePyramid]] = []
        self._scans: list[tuple[Point, ...]] = []
        self._map: np.ndarray | None = None  # log-odds on the raster of the scenario
        self.matches: list[Match] = []  # accepted loop closures, before refinement

    @property
    def name(self) -> str:
        return "cartographer"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.BEAM}

    # --- front end ----------------------------------------------------------------

    def _localize(self, odom: Twist, scan: tuple[Point, ...]) -> Pose:
        predicted = pose_compose(self._graph.poses[-1], odom)
        submap = self._active[0]
        frame = self._graph.poses[submap.first]
        guess = _relative(frame, predicted)
        return _placed(frame, match(submap, scan, guess, self._prior, self._match_sigma))

    def _insert(self, t: int, pose: Pose, scan: tuple[Point, ...]) -> None:
        if not self._active or self._active[-1].scans == self._submap_scans:
            self._active.append(Submap(t, self._resolution, self._half_extent))
        for submap in self._active:
            frame = self._graph.poses[submap.first]
            submap.insert(_relative(frame, pose), scan, self._hit, self._miss)

    def _retire(self) -> None:
        if self._active[0].scans == 2 * self._submap_scans:
            submap = self._active.pop(0)
            self._finished.append((submap, ScorePyramid(submap, self._depth)))

    # --- loop closure -------------------------------------------------------------

    def _near(self, submap: Submap, pose: Pose) -> bool:
        """Is the pose close to a pose from which the submap was built?"""
        members = self._graph.poses[submap.first : submap.first + submap.scans]
        return any(
            (pose.x - p.x) * (pose.x - p.x) + (pose.y - p.y) * (pose.y - p.y)
            <= self._radius * self._radius
            for p in members
        )

    def _search_loops(
        self, t: int, pose: Pose, scan: tuple[Point, ...], recorder: TraceRecorder | None
    ) -> None:
        for submap, pyramid in self._finished:
            # A submap that was left a moment ago says nothing about the drift.
            gap = t - (submap.first + submap.scans - 1)
            if gap < self._min_gap or not self._near(submap, pose):
                continue
            guess = _relative(self._graph.poses[submap.first], pose)
            found = search(submap, pyramid, scan, guess, self._window, self._min_score)
            if found is None:
                continue
            self.matches.append(found)
            refined = match(submap, scan, found.pose, self._prior, self._match_sigma)
            self._graph.add_loop(
                submap.first, t, Twist(refined.x, refined.y, refined.theta), recorder
            )

    # --- lifecycle ------------------------------------------------------------------

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        assert self.episode is not None
        grid = self.episode.grid
        scan = step.scan or ()
        if step.odom is None:
            pose = self._start
            self._map = np.zeros((grid.height, grid.width), dtype=np.float64)
        else:
            pose = self._localize(step.odom, scan)
        assert self._map is not None
        self._graph.poses.append(pose)
        self._scans.append(scan)
        self._insert(step.t, pose, scan)
        touched = add_scan(self._map, grid, pose, scan, self._hit)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            recorder.map_updated(step.t, [(r, c, float(self._map[r][c])) for r, c in touched])
        for submap in self._active:
            if submap.first != step.t:
                d = pose_minus(self._graph.poses[submap.first], pose)
                self._graph.add_edge(submap.first, step.t, d, recorder)
        if self._close_loops:
            self._search_loops(step.t, pose, scan, recorder)
        self._retire()

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        assert self.episode is not None and self._map is not None
        grid = self.episode.grid
        poses = self._graph.solve_weighted(
            self._options, lambda _k, chi2: [huber(c, self._huber) for c in chi2], recorder
        )
        field = np.zeros((grid.height, grid.width), dtype=np.float64)
        for pose, scan in zip(poses, self._scans, strict=True):
            add_scan(field, grid, pose, scan, self._hit)
        if recorder is not None:
            changed = np.argwhere(field != self._map)
            recorder.map_updated(
                len(poses) - 1, [(int(r), int(c), float(field[r][c])) for r, c in changed]
            )
        return EstimateResult(
            poses=tuple(poses), grid=LogOddsGrid(grid.resolution, grid.origin, field)
        )


def _relative(frame: Pose, pose: Pose) -> Pose:
    d = pose_minus(frame, pose)
    return Pose(d.dx, d.dy, d.dtheta)


def _placed(frame: Pose, pose: Pose) -> Pose:
    return pose_compose(frame, Twist(pose.x, pose.y, pose.theta))
