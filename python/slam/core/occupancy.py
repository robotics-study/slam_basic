"""Which grid cells a laser beam passes, for every algorithm that builds an occupancy grid."""

from __future__ import annotations

from typing import Protocol

import numpy as np

from .geometry import robot_to_world
from .types import Cell, Point, Pose


class Raster(Protocol):
    """The geometry of a grid. Every grid map of the site and of an algorithm provides it."""

    @property
    def height(self) -> int: ...

    @property
    def resolution(self) -> float: ...

    @property
    def origin(self) -> tuple[float, float]: ...

    def in_bounds(self, row: int, col: int) -> bool: ...

    def world_to_cell(self, x: float, y: float) -> Cell: ...


def cells_along(grid: Raster, from_pt: Point, to_pt: Point) -> list[Cell]:
    """Cells entered along the CLOSED segment from_pt → to_pt, in traversal order —
    the last one is the endpoint's cell (the "hit"). Fixed DDA arithmetic mirrors
    core/sim.raycast's step rule on the raw segment vector (no angle roundtrip):
    tMax starts at the ray parameter of the next grid-line crossing and advances by
    res/|d|; an axis with delta 0 never steps; a tie (tMaxX == tMaxY) takes Y. The
    walk terminates because the endpoint lies inside the target cell — or it leaves
    the raster, and the last in-bounds cell becomes the hit."""
    x0, y0 = from_pt
    dx = to_pt[0] - x0
    dy = to_pt[1] - y0
    h = grid.height  # row index grows downward — only the height enters tMax
    r, c = grid.world_to_cell(x0, y0)
    if not grid.in_bounds(r, c):
        return []  # the estimate itself sits off-raster — nothing exists out there
    target = grid.world_to_cell(to_pt[0], to_pt[1])
    cells: list[Cell] = [(r, c)]
    if (r, c) == target:
        return cells  # degenerate segment (or same cell): the start IS the hit

    ox, oy = grid.origin
    res = grid.resolution
    if dx > 0.0:
        step_x, t_max_x = 1, (ox + (c + 1) * res - x0) / dx
    elif dx < 0.0:
        step_x, t_max_x = -1, (ox + c * res - x0) / dx
    else:
        step_x, t_max_x = 0, float("inf")
    if dy > 0.0:
        step_y, t_max_y = -1, (oy + (h - r) * res - y0) / dy  # row index grows downward
    elif dy < 0.0:
        step_y, t_max_y = 1, (oy + (h - 1 - r) * res - y0) / dy
    else:
        step_y, t_max_y = 0, float("inf")
    delta_x = res / abs(dx) if dx != 0.0 else float("inf")
    delta_y = res / abs(dy) if dy != 0.0 else float("inf")

    while True:
        if t_max_x < t_max_y:
            c += step_x
            t_max_x += delta_x
        else:
            r += step_y
            t_max_y += delta_y
        if not grid.in_bounds(r, c):
            return cells  # left the raster — last in-bounds cell absorbs the hit
        cells.append((r, c))
        if (r, c) == target:
            return cells


def add_scan(
    field: np.ndarray, grid: Raster, pose: Pose, scan: tuple[Point, ...], logit: float
) -> list[Cell]:
    """Add the evidence of one scan to the log-odds `field`: +logit for the cell of an end
    point, -logit for every cell before it. Returns the touched cells, row-major."""
    touched: set[Cell] = set()
    for z in scan:
        cells = cells_along(grid, (pose.x, pose.y), robot_to_world(z, pose))
        for i, (r, c) in enumerate(cells):
            field[r][c] += logit if i == len(cells) - 1 else -logit
        touched.update(cells)
    return sorted(touched)
