"""Branch-and-bound scan matching (Hess, Kohler, Rapp & Andor, ICRA 2016): the best pose of a
scan in a window around a guess, without scoring every candidate.

A candidate is a rotation and a shift by whole cells. Its score is the sum over the end points
of the probability in the cell each one falls into. A node of height h stands for 2^h x 2^h
shifts, and its bound replaces every term by the maximum over the cells which that end point
visits under these shifts. These maxima are computed once per submap and height, so
a bound costs as much as the score of one candidate. At height 0 the bound is the score.

The bound holds for the rounded sums too: both sums run over the end points in the same order,
and rounding to nearest preserves the order of two sums whose terms are ordered.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..core.geometry import robot_to_world
from ..core.types import Cell, Point, Pose
from .submap import P_MIN, Submap


class ScorePyramid:
    """Level h holds in (r, c) the maximum of the submap over the 2^h x 2^h cells that start
    at (r, c). The levels cover the known part of the submap; everything else is P_MIN."""

    def __init__(self, submap: Submap, depth: int) -> None:
        known = np.array(submap.known).reshape(submap.size, submap.size)
        rows = np.nonzero(known.any(axis=1))[0]
        cols = np.nonzero(known.any(axis=0))[0]
        r0, r1 = int(rows[0]), int(rows[-1]) + 1
        c0, c1 = int(cols[0]), int(cols[-1]) + 1
        grid = np.array(submap.probability).reshape(submap.size, submap.size)
        level = grid[r0:r1, c0:c1]
        self._row0 = [r0]
        self._col0 = [c0]
        self._shape = [level.shape]
        self._levels: list[list[float]] = [level.ravel().tolist()]
        for h in range(depth):
            w = 1 << h
            # Blocks that start up to w cells before the known part still reach into it.
            wide = np.full((level.shape[0] + 2 * w, level.shape[1] + 2 * w), P_MIN)
            wide[w:-w, w:-w] = level
            level = np.maximum(
                np.maximum(wide[:-w, :-w], wide[:-w, w:]), np.maximum(wide[w:, :-w], wide[w:, w:])
            )
            self._row0.append(self._row0[-1] - w)
            self._col0.append(self._col0[-1] - w)
            self._shape.append(level.shape)
            self._levels.append(level.ravel().tolist())

    @property
    def depth(self) -> int:
        return len(self._levels) - 1

    def score(self, h: int, cells: list[Cell], di: int, dj: int) -> float:
        """Sum over the end points, shifted by (di, dj) cells, of level h."""
        level = self._levels[h]
        height, width = self._shape[h]
        r0 = self._row0[h] - di
        c0 = self._col0[h] - dj
        total = 0.0
        for row, col in cells:
            r = row - r0
            c = col - c0
            inside = 0 <= r < height and 0 <= c < width
            total += level[r * width + c] if inside else P_MIN
        return total


@dataclass(frozen=True)
class Window:
    """Half the size of the search window and the size of its steps."""

    xy: float
    theta: float
    resolution: float

    def cells(self) -> int:
        return math.ceil(self.xy / self.resolution)

    def angle_step(self, scan: tuple[Point, ...]) -> float:
        """The rotation that moves the farthest end point by one cell."""
        far = 0.0
        for x, y in scan:
            far = max(far, x * x + y * y)
        return math.acos(1.0 - self.resolution * self.resolution / (2.0 * far))


@dataclass(frozen=True)
class Match:
    pose: Pose
    score: float  # mean probability under the end points
    evaluations: int  # scores and bounds computed
    candidates: int  # size of the window


def search(
    submap: Submap,
    pyramid: ScorePyramid,
    scan: tuple[Point, ...],
    guess: Pose,
    window: Window,
    min_score: float,
) -> Match | None:
    """The candidate with the largest score, or None if no score exceeds `min_score`.
    Depth-first, the child with the larger bound first; ties keep the order of the children."""
    step = window.angle_step(scan)
    turns = math.ceil(window.theta / step)
    reach = window.cells()
    poses = [
        Pose(guess.x, guess.y, guess.theta + float(a) * step) for a in range(-turns, turns + 1)
    ]
    cells = [[submap.world_to_cell(*robot_to_world(z, pose)) for z in scan] for pose in poses]

    evaluations = 0
    best = min_score * float(len(scan))
    found: tuple[int, int, int] | None = None

    def bounds(nodes: list[tuple[int, int, int]], h: int) -> list[tuple[float, int, int, int, int]]:
        """Nodes with their bounds, the most promising one last (the top of the stack)."""
        nonlocal evaluations
        evaluations += len(nodes)
        scored = [(pyramid.score(h, cells[a], i, j), h, a, i, j) for a, i, j in nodes]
        return sorted(scored, key=lambda node: -node[0])[::-1]

    root = 1 << pyramid.depth
    stack = bounds(
        [
            (a, i, j)
            for a in range(len(poses))
            for i in range(-reach, reach + 1, root)
            for j in range(-reach, reach + 1, root)
        ],
        pyramid.depth,
    )
    while stack:
        bound, h, a, i, j = stack.pop()
        if bound <= best:
            continue
        if h == 0:
            best, found = bound, (a, i, j)
            continue
        half = 1 << (h - 1)
        children = [
            (a, i + di, j + dj)
            for di in (0, half)
            for dj in (0, half)
            if i + di <= reach and j + dj <= reach
        ]
        stack += bounds(children, h - 1)

    if found is None:
        return None
    a, i, j = found
    # A shift by one row down is a shift by one cell toward smaller y.
    pose = Pose(
        guess.x + float(j) * submap.resolution,
        guess.y - float(i) * submap.resolution,
        poses[a].theta,
    )
    side = 2 * reach + 1
    return Match(pose, best / float(len(scan)), evaluations, len(poses) * side * side)
