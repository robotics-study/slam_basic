"""gmapping — grid-based FastSLAM with an improved proposal and adaptive resampling
(Grisetti, Stachniss & Burgard, IEEE T-RO 23(1), 2007). A Rao-Blackwellized particle filter:
the trajectory is represented by particles, and every particle carries its own occupancy grid.

- MAP: per cell the log-odds of grid_mapping plus the sum of the end points that fell into the
  cell. Their mean says where in the cell the surface is, so that matching is finer than a cell.
- LIKELIHOOD of a scan at a pose: per beam exp(−d²/2σ²), where d is the distance of the end
  point to the nearest wall, capped at one cell. A wall is made of the straight segments
  between the means of neighboring occupied cells, searched in the 3×3 block around the end
  point. Single points instead of segments would hold the robot in place along a wall.
- PROPOSAL: a hill climber finds the mode of p(z|m,x)·p(x|x',u). The product is evaluated on a
  5×5×5 lattice of robot-frame offsets around the mode, which gives a Gaussian. The new
  pose is drawn from it, and the weight is multiplied by η, the integral of the
  product, which is the sum over the lattice times the volume of a lattice cell.
- FALLBACK: if fewer than `min_match` of the beams meet a surface of the map at the mode, the
  pose is drawn from the motion model and the weight is multiplied by p(z|m,x).
- RESAMPLE: systematic, when N_eff < resample_threshold · M.
- MEMORY: a map consists of tiles of 8×8 cells. Updating a map replaces the tiles that the
  scan touches and keeps the others, and copying a particle copies the references to the tiles.

The reported pose and map are those of the particle with the largest weight before resampling
(ties: the smallest index).

DRAW ORDER (part of the contract). t = 0: none, the start pose is known. t ≥ 1: for
i = 0..M−1 three gaussians, whichever proposal is used, then ONE uniform if the step resamples.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..core.estimator import Capability, Estimator
from ..core.geometry import pose_compose, pose_minus, robot_to_world, wrap
from ..core.least_squares import cholesky
from ..core.occupancy import cells_along
from ..core.params import ParamSet
from ..core.particles import effective_sample_size, pose_statistics, systematic
from ..core.rng import Stream, substream
from ..core.trace import TraceRecorder
from ..core.types import Cell, EstimateResult, LogOddsGrid, Point, Pose, ScanGrid, Step, Twist

TILE = 8  # cells per side of a tile
LATTICE = (-2.0, -1.0, 0.0, 1.0, 2.0)  # offsets per axis, in units of the spacing


class Tile:
    """Log-odds, number of end points and their coordinate sums for TILE × TILE cells."""

    __slots__ = ("hits", "log_odds", "sum_x", "sum_y")

    def __init__(self, source: Tile | None = None) -> None:
        n = TILE * TILE
        self.log_odds: list[float] = [0.0] * n if source is None else source.log_odds[:]
        self.hits: list[int] = [0] * n if source is None else source.hits[:]
        self.sum_x: list[float] = [0.0] * n if source is None else source.sum_x[:]
        self.sum_y: list[float] = [0.0] * n if source is None else source.sum_y[:]


@dataclass(frozen=True)
class TileMap:
    """The map of one particle. Never modified after construction, so particles share it."""

    grid: ScanGrid  # geometry only
    columns: int  # tiles per row
    tiles: tuple[Tile | None, ...]

    @staticmethod
    def empty(grid: ScanGrid) -> TileMap:
        columns = (grid.width + TILE - 1) // TILE
        rows = (grid.height + TILE - 1) // TILE
        return TileMap(grid, columns, (None,) * (rows * columns))

    def index(self, r: int, c: int) -> tuple[int, int]:
        return (r // TILE) * self.columns + c // TILE, (r % TILE) * TILE + c % TILE

    def surface(self, r: int, c: int) -> Point | None:
        """Mean end point of an occupied cell, None for a cell that is not occupied."""
        if not self.grid.in_bounds(r, c):
            return None
        t, k = self.index(r, c)
        tile = self.tiles[t]
        if tile is None or tile.log_odds[k] <= 0.0:
            return None
        n = tile.hits[k]
        return tile.sum_x[k] / n, tile.sum_y[k] / n

    def updated(self, pose: Pose, scan: tuple[Point, ...], logit: float) -> TileMap:
        """The map after one scan: +logit for the cell of an end point, −logit before it."""
        tiles = list(self.tiles)
        fresh: set[int] = set()
        origin = (pose.x, pose.y)
        for z in scan:
            end = robot_to_world(z, pose)
            cells = cells_along(self.grid, origin, end)
            for i, (r, c) in enumerate(cells):
                t, k = self.index(r, c)
                if t not in fresh:
                    fresh.add(t)
                    tiles[t] = Tile(tiles[t])
                tile = tiles[t]
                assert tile is not None
                if i < len(cells) - 1:
                    tile.log_odds[k] -= logit
                else:
                    tile.log_odds[k] += logit
                    tile.hits[k] += 1
                    tile.sum_x[k] += end[0]
                    tile.sum_y[k] += end[1]
        return TileMap(self.grid, self.columns, tuple(tiles))

    def changes(self, before: TileMap) -> list[tuple[int, int, float]]:
        """Cells whose log-odds differ from another map, row-major. Shared tiles cannot."""
        out: list[tuple[int, int, float]] = []
        for t, (new, old) in enumerate(zip(self.tiles, before.tiles, strict=True)):
            if new is old:
                continue
            for k in range(TILE * TILE):
                a = 0.0 if new is None else new.log_odds[k]
                if a != (0.0 if old is None else old.log_odds[k]):
                    r = (t // self.columns) * TILE + k // TILE
                    out.append((r, (t % self.columns) * TILE + k % TILE, a))
        return sorted(out)


# The points (x, y) + s·(dx, dy), 0 ≤ s ≤ 1, and dx² + dy². A single point if that is 0.
Segment = tuple[float, float, float, float, float]


class ScanLikelihood:
    """log p(z | m, x) of one scan in one map, up to a constant."""

    def __init__(self, tiles: TileMap, scan: tuple[Point, ...], sigma: float) -> None:
        self.beams = len(scan)
        self._map = tiles
        self._scan = scan
        self._cap = tiles.grid.resolution * tiles.grid.resolution
        self._scale = -0.5 / (sigma * sigma)
        self._near: dict[Cell, list[Segment]] = {}  # walls in the 3×3 block around a cell

    def _walls(self, cell: Cell) -> list[Segment]:
        found = self._near.get(cell)
        if found is not None:
            return found
        r, c = cell
        block = [self._map.surface(r + k // 3 - 1, c + k % 3 - 1) for k in range(9)]
        joined = [False] * 9
        found = self._near[cell] = []
        for k, p in enumerate(block):
            if p is None:
                continue
            for n, inside in ((k + 1, k % 3 < 2), (k + 3, k < 6)):
                q = block[n] if inside else None
                if q is not None:
                    dx = q[0] - p[0]
                    dy = q[1] - p[1]
                    found.append((p[0], p[1], dx, dy, dx * dx + dy * dy))
                    joined[k] = joined[n] = True
            if not joined[k]:
                found.append((p[0], p[1], 0.0, 0.0, 0.0))
        return found

    def at(self, pose: Pose) -> tuple[float, int]:
        """The log-likelihood and the number of beams that end close to a wall."""
        cos = math.cos(pose.theta)
        sin = math.sin(pose.theta)
        total = 0.0
        matched = 0
        for zx, zy in self._scan:
            x = pose.x + (cos * zx - sin * zy)
            y = pose.y + (sin * zx + cos * zy)
            best = self._cap
            for px, py, dx, dy, square in self._walls(self._map.grid.world_to_cell(x, y)):
                ex = x - px
                ey = y - py
                along = ex * dx + ey * dy
                if along > 0.0:  # otherwise the first end of the segment is the closest point
                    part = along / square if along < square else 1.0
                    ex -= part * dx
                    ey -= part * dy
                d2 = ex * ex + ey * ey
                if d2 < best:
                    best = d2
            total += best
            if best < self._cap:
                matched += 1
        return self._scale * total, matched


class GMapping(Estimator):
    """Rao-Blackwellized particle filter with one occupancy grid per particle."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._m = params.get_int("n_particles")
        self._threshold = params.get_float("resample_threshold")
        self._sigma_xy = params.get_float("sigma_xy")
        self._sigma_theta = params.get_float("sigma_theta")
        self._sigma_hit = params.get_float("sigma_hit")
        self._min_match = params.get_float("min_match")
        self._improved = params.get_bool("improved_proposal")
        self._search = Twist(
            params.get_float("search_xy"), params.get_float("search_xy"),
            params.get_float("search_theta"),
        )
        self._halvings = params.get_int("search_halvings")
        self._spacing = (
            params.get_float("lattice_xy"), params.get_float("lattice_xy"),
            params.get_float("lattice_theta"),
        )
        # The lattice sums the motion model without its normalizer. The volume of a lattice cell
        # divided by the normalizer turns the sum into the integral, on the same scale as the
        # likelihood that weights a particle drawn from the motion model.
        volume = self._spacing[0] * self._spacing[1] * self._spacing[2]
        spread = self._sigma_xy * self._sigma_xy * self._sigma_theta
        tau = 2.0 * math.pi
        self._log_volume = math.log(volume / (tau * math.sqrt(tau) * spread))
        p_hit = params.get_float("p_hit")
        self._logit = math.log(p_hit / (1.0 - p_hit))
        self._rng = substream(params.get_int("seed"), Stream.ESTIMATOR)
        start = Pose(
            params.get_float("x0"),
            params.get_float("y0"),
            math.radians(params.get_float("theta_deg")),
        )
        self._particles = [start] * self._m
        self._w = [1.0 / float(self._m)] * self._m
        self._maps: list[TileMap] = []
        self._reported: TileMap | None = None
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "gmapping"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.BEAM}

    # --- proposal -------------------------------------------------------------

    def _log_motion(self, before: Pose, u: Twist, pose: Pose) -> float:
        """log p(x | x', u) up to a constant. The noise is additive on the odometry."""
        d = pose_minus(before, pose)
        ex = (d.dx - u.dx) / self._sigma_xy
        ey = (d.dy - u.dy) / self._sigma_xy
        et = wrap(d.dtheta - u.dtheta) / self._sigma_theta
        return -0.5 * (ex * ex + ey * ey + et * et)

    def _climb(self, before: Pose, u: Twist, likelihood: ScanLikelihood) -> tuple[Pose, int]:
        """Mode of p(z|m,x)·p(x|x',u) by coordinate steps that shrink, from the odometry."""
        pose = pose_compose(before, u)
        fit, matched = likelihood.at(pose)
        best = fit + self._log_motion(before, u, pose)
        step = self._search
        for _ in range(self._halvings + 1):
            improved = True
            while improved:
                improved = False
                center = pose
                for move in (
                    Twist(step.dx, 0.0, 0.0), Twist(-step.dx, 0.0, 0.0),
                    Twist(0.0, step.dy, 0.0), Twist(0.0, -step.dy, 0.0),
                    Twist(0.0, 0.0, step.dtheta), Twist(0.0, 0.0, -step.dtheta),
                ):
                    trial = pose_compose(center, move)
                    fit, count = likelihood.at(trial)
                    value = fit + self._log_motion(before, u, trial)
                    if value > best:
                        best, pose, matched, improved = value, trial, count, True
            step = Twist(0.5 * step.dx, 0.5 * step.dy, 0.5 * step.dtheta)
        return pose, matched

    def _draw(
        self, before: Pose, u: Twist, likelihood: ScanLikelihood, eps: tuple[float, float, float]
    ) -> tuple[Pose, float]:
        """New pose of one particle and the log of its weight factor."""
        if self._improved:
            mode, matched = self._climb(before, u, likelihood)
            if matched >= self._min_match * float(likelihood.beams):
                return self._improved_draw(before, u, likelihood, mode, eps)
        pose = pose_compose(
            before,
            Twist(
                u.dx + self._sigma_xy * eps[0],
                u.dy + self._sigma_xy * eps[1],
                u.dtheta + self._sigma_theta * eps[2],
            ),
        )
        return pose, likelihood.at(pose)[0]

    def _improved_draw(
        self, before: Pose, u: Twist, likelihood: ScanLikelihood, mode: Pose,
        eps: tuple[float, float, float],
    ) -> tuple[Pose, float]:
        offsets: list[tuple[float, float, float]] = []
        logs: list[float] = []
        sx, sy, st = self._spacing
        for i in LATTICE:
            for j in LATTICE:
                for k in LATTICE:
                    offset = (i * sx, j * sy, k * st)
                    pose = pose_compose(mode, Twist(*offset))
                    offsets.append(offset)
                    logs.append(likelihood.at(pose)[0] + self._log_motion(before, u, pose))
        top = max(logs)
        q = [math.exp(v - top) for v in logs]
        eta = 0.0
        for v in q:
            eta += v
        mean = [0.0, 0.0, 0.0]
        for v, o in zip(q, offsets, strict=True):
            for a in range(3):
                mean[a] += v * o[a]
        mean = [v / eta for v in mean]
        cov = [[0.0] * 3 for _ in range(3)]
        for v, o in zip(q, offsets, strict=True):
            for a in range(3):
                for b in range(3):
                    cov[a][b] += v * ((o[a] - mean[a]) * (o[b] - mean[b]))
        for a in range(3):
            for b in range(3):
                cov[a][b] /= eta
            # A lattice point stands for an interval of this width, so the variance within
            # the interval is added. It also keeps the covariance positive definite.
            cov[a][a] += self._spacing[a] * self._spacing[a] / 12.0
        low = cholesky(cov)
        assert low is not None
        drawn = Twist(
            mean[0] + low[0][0] * eps[0],
            mean[1] + (low[1][0] * eps[0] + low[1][1] * eps[1]),
            mean[2] + ((low[2][0] * eps[0] + low[2][1] * eps[1]) + low[2][2] * eps[2]),
        )
        return pose_compose(mode, drawn), top + math.log(eta) + self._log_volume

    # --- filter ---------------------------------------------------------------

    def _reweight(self, log_factor: list[float]) -> None:
        """Subtracting the maximum keeps exp from underflowing for all particles at once."""
        logs = [math.log(w) + f if w > 0.0 else -math.inf
                for w, f in zip(self._w, log_factor, strict=True)]
        top = max(logs)
        raw = [math.exp(v - top) for v in logs]
        total = 0.0
        for v in raw:
            total += v
        self._w = [v / total for v in raw]

    def _advance(self, u: Twist, scan: tuple[Point, ...]) -> None:
        log_factor: list[float] = []
        for i in range(self._m):
            eps = (self._rng.gaussian(), self._rng.gaussian(), self._rng.gaussian())
            likelihood = ScanLikelihood(self._maps[i], scan, self._sigma_hit)
            self._particles[i], factor = self._draw(self._particles[i], u, likelihood, eps)
            log_factor.append(factor)
            self._maps[i] = self._maps[i].updated(self._particles[i], scan, self._logit)
        self._reweight(log_factor)

    def _resample(self) -> list[int] | None:
        """The ancestor of every new particle, or None if the set was kept."""
        if effective_sample_size(self._w) >= self._threshold * float(self._m):
            return None
        ancestors = systematic(self._w, self._rng.uniform01())
        self._particles = [self._particles[a] for a in ancestors]
        self._maps = [self._maps[a] for a in ancestors]
        self._w = [1.0 / float(self._m)] * self._m
        return ancestors

    # --- lifecycle ------------------------------------------------------------

    def tile_counts(self) -> tuple[int, int]:
        """Tiles the particle maps refer to, and how many of them exist in memory."""
        tiles = [tile for m in self._maps for tile in m.tiles if tile is not None]
        return len(tiles), len({id(tile) for tile in tiles})

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        assert self.episode is not None
        scan = step.scan or ()
        if step.odom is None:
            start = TileMap.empty(self.episode.grid)
            self._reported = start
            self._maps = [start.updated(self._particles[0], scan, self._logit)] * self._m
        else:
            self._advance(step.odom, scan)
        _, deviation = pose_statistics(self._particles, self._w)
        best = self._w.index(max(self._w))
        pose, best_map = self._particles[best], self._maps[best]
        ancestors = self._resample()
        self._poses.append(pose)
        if recorder is not None:
            assert self._reported is not None
            recorder.pose_estimated(step.t, pose, deviation)
            recorder.particles_updated(
                step.t,
                [(p.x, p.y, p.theta, w) for p, w in zip(self._particles, self._w, strict=True)],
                ancestors,
            )
            recorder.map_updated(step.t, best_map.changes(self._reported))
        self._reported = best_map

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        assert self.episode is not None and self._reported is not None
        grid = self.episode.grid
        field = np.zeros((grid.height, grid.width), dtype=np.float64)
        for r, c, value in self._reported.changes(TileMap.empty(grid)):
            field[r][c] = value
        return EstimateResult(
            poses=tuple(self._poses),
            grid=LogOddsGrid(grid.resolution, grid.origin, field),
        )
