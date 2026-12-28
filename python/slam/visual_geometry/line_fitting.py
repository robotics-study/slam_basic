"""A wall in a planar scan with outliers, the example problem of the page "RANSAC".

A line is (nx, ny, d) with a unit normal and n . p = d. Least squares over all points is
the right estimator for Gaussian errors, and a single distant point can turn it by any
amount. C++ mirror: slam/visual_geometry/line_fitting.hpp.
"""

from __future__ import annotations

import math

from ..core.linalg import svd
from ..core.ransac import RansacResult, ransac
from ..core.rng import Rng
from ..core.types import Point, Vec3

Line = Vec3


def distance(line: Line, p: Point) -> float:
    return abs(line[0] * p[0] + line[1] * p[1] - line[2])


def line_through(p: Point, q: Point) -> Line | None:
    """None when the points coincide."""
    dx, dy = q[0] - p[0], q[1] - p[1]
    length = math.sqrt(dx * dx + dy * dy)
    if length == 0.0:
        return None
    nx, ny = -dy / length, dx / length
    return (nx, ny, nx * p[0] + ny * p[1])


def fit_line(points: list[Point]) -> Line:
    """Total least squares: the line through the centroid whose normal is the direction in
    which the points vary least. Needs two distinct points."""
    n = len(points)
    mx = my = 0.0
    for x, y in points:
        mx += x
        my += y
    mx /= n
    my /= n
    xx = xy = yy = 0.0
    for x, y in points:
        dx, dy = x - mx, y - my
        xx += dx * dx
        xy += dx * dy
        yy += dy * dy
    v = svd([[xx, xy], [xy, yy]]).v
    nx, ny = v[0][1], v[1][1]
    return (nx, ny, nx * mx + ny * my)


def ransac_line(
    points: list[Point],
    threshold: float,
    rng: Rng,
    confidence: float = 0.99,
    max_trials: int = 1000,
) -> tuple[Line, RansacResult[Line]] | None:
    """The least-squares line of the consensus set, and the search that found the set."""

    def fit(sample: tuple[int, ...]) -> list[Line]:
        line = line_through(points[sample[0]], points[sample[1]])
        return [] if line is None else [line]

    found = ransac(
        len(points), 2, fit, lambda line, i: distance(line, points[i]), threshold, rng,
        confidence, max_trials,
    )  # fmt: skip
    if found is None:
        return None
    return fit_line([points[i] for i in found.inliers]), found


def wall_scan(
    start: Point, end: Point, count: int, outliers: int, sigma: float, box: tuple[Point, Point],
    rng: Rng,
) -> list[Point]:  # fmt: skip
    """`count` points: the first `outliers` uniform in the box (low, high corner), the rest
    on the wall from start to end with Gaussian errors perpendicular to it."""
    points: list[Point] = []
    (x0, y0), (x1, y1) = box
    for _ in range(outliers):
        x = x0 + (x1 - x0) * rng.uniform01()
        points.append((x, y0 + (y1 - y0) * rng.uniform01()))
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.sqrt(dx * dx + dy * dy)
    for _ in range(count - outliers):
        s = rng.uniform01()
        e = rng.gaussian(0.0, sigma)
        points.append((start[0] + s * dx - e * dy / length, start[1] + s * dy + e * dx / length))
    return points
