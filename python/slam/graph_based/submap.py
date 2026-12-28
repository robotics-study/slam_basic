"""Submaps of Cartographer (Hess, Kohler, Rapp & Andor, ICRA 2016): a probability grid built
from a few consecutive scans, and the least squares problem that aligns a scan with it.

- FRAME: the frame of a submap is the pose of its first scan. The grid is a square around it,
  so nothing in the grid depends on where the submap lies in the world. A later correction of
  the trajectory moves the submap as a rigid body.
- UPDATE: every cell is updated at most once per scan. Cells with an end point are hits, all
  other cells on a beam are misses. The odds are multiplied (log-odds are added) and the
  probability is clamped to [P_MIN, P_MAX].
- LOOKUP between the cell centers is bicubic, which makes the residual differentiable.
  A cell that no beam has reached counts as P_MIN.
"""

from __future__ import annotations

import math

from ..core.factors import pose_variable, prior_residual, to_pose
from ..core.geometry import robot_to_world
from ..core.least_squares import Matrix, Options, Residual, Vector, optimize
from ..core.occupancy import cells_along
from ..core.types import Cell, Point, Pose

P_MIN = 0.1
P_MAX = 0.97
MATCHING = Options(method="lm", max_iterations=20, step_tolerance=1e-4)


def log_odds(p: float) -> float:
    return math.log(p / (1.0 - p))


class Submap:
    """A probability grid of size x size cells centered on the pose of its first scan."""

    def __init__(self, first: int, resolution: float, half_extent: float) -> None:
        self.first = first  # the node whose pose is the frame of this submap
        self.scans = 0
        cells = math.ceil(half_extent / resolution)
        self.size = 2 * cells
        self.resolution = resolution
        self.half = float(cells) * resolution
        self._log_odds = [0.0] * (self.size * self.size)
        self.known = [False] * (self.size * self.size)
        self.probability = [P_MIN] * (self.size * self.size)

    # --- geometry (row 0 is the edge with the largest y, as in every grid of the site) ---

    @property
    def height(self) -> int:
        return self.size

    @property
    def origin(self) -> tuple[float, float]:
        return -self.half, -self.half

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.size and 0 <= col < self.size

    def world_to_cell(self, x: float, y: float) -> Cell:
        return (
            self.size - 1 - math.floor((y + self.half) / self.resolution),
            math.floor((x + self.half) / self.resolution),
        )

    # --- update -----------------------------------------------------------------

    def insert(self, pose: Pose, scan: tuple[Point, ...], hit: float, miss: float) -> None:
        """One scan taken at `pose` (submap frame). `hit` and `miss` are log-odds."""
        hits: set[int] = set()
        passed: set[int] = set()
        for z in scan:
            cells = cells_along(self, (pose.x, pose.y), robot_to_world(z, pose))
            index = [r * self.size + c for r, c in cells]
            hits.update(index[-1:])
            passed.update(index[:-1])
        for k in sorted(hits):
            self._add(k, hit)
        for k in sorted(passed - hits):
            self._add(k, miss)
        self.scans += 1

    def _add(self, k: int, evidence: float) -> None:
        value = self._log_odds[k] + evidence
        value = min(log_odds(P_MAX), max(log_odds(P_MIN), value))
        self._log_odds[k] = value
        self.known[k] = True
        self.probability[k] = 1.0 - 1.0 / (1.0 + math.exp(value))

    # --- lookup -----------------------------------------------------------------

    def at(self, row: int, col: int) -> float:
        return self.probability[row * self.size + col] if self.in_bounds(row, col) else P_MIN

    def smooth(self, x: float, y: float) -> tuple[float, float, float]:
        """Bicubic interpolation M(x, y) and its derivatives by x and y."""
        u = (x + self.half) / self.resolution - 0.5
        v = float(self.size) - (y + self.half) / self.resolution - 0.5
        col = math.floor(u)
        row = math.floor(v)
        fu = u - float(col)
        fv = v - float(row)
        values: list[float] = []
        slopes: list[float] = []
        for r in range(row - 1, row + 3):
            value, slope = _cubic(
                self.at(r, col - 1), self.at(r, col), self.at(r, col + 1), self.at(r, col + 2), fu
            )
            values.append(value)
            slopes.append(slope)
        value, dv = _cubic(values[0], values[1], values[2], values[3], fv)
        du, _ = _cubic(slopes[0], slopes[1], slopes[2], slopes[3], fv)
        return value, du / self.resolution, -dv / self.resolution


def _cubic(a: float, b: float, c: float, d: float, t: float) -> tuple[float, float]:
    """The Catmull-Rom spline through b (t = 0) and c (t = 1), and its derivative by t."""
    k3 = 0.5 * ((3.0 * (b - c) + d) - a)
    k2 = 0.5 * (((2.0 * a - 5.0 * b) + 4.0 * c) - d)
    k1 = 0.5 * (c - a)
    return b + t * (k1 + t * (k2 + t * k3)), k1 + t * (2.0 * k2 + t * (3.0 * k3))


def occupied_space_residual(submap: Submap, z: Point, information: Matrix) -> Residual:
    """1 - M(T h) for one end point h: zero if the map is certain of a wall there."""

    def evaluate(state: list[Vector]) -> tuple[Vector, list[Matrix]]:
        x, y, theta = state[0]
        c = math.cos(theta)
        s = math.sin(theta)
        rx = c * z[0] - s * z[1]
        ry = s * z[0] + c * z[1]
        m, mx, my = submap.smooth(x + rx, y + ry)
        return [1.0 - m], [[[-mx, -my, mx * ry - my * rx]]]

    return Residual((0,), information, evaluate)


def match(
    submap: Submap, scan: tuple[Point, ...], guess: Pose, prior: Matrix, sigma: float
) -> Pose:
    """The pose near `guess` that puts the end points on the walls of the submap. The prior
    with the information `prior` decides the directions in which the scan says nothing."""
    information = [[1.0 / (sigma * sigma)]]
    residuals = [prior_residual(0, guess, prior)]
    residuals += [occupied_space_residual(submap, z, information) for z in scan]
    return to_pose(optimize([pose_variable(guess)], residuals, MATCHING).state[0])
