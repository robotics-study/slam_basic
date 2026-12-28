"""Localization from bearings to known landmarks, the example problem of the page
"Nonlinear Least Squares".

The unknown is one position x = (x, y). The heading is known, so a camera or a direction
finder yields the direction to landmark l in the world frame, and the residual is
e = wrap(z - atan2(l_y - y, l_x - x)). Its derivative falls with the distance to the
landmark. Far away the linear model therefore predicts a change that the true bearing
cannot make, and the Gauss-Newton step overshoots.
C++ mirror: slam/foundations/nonlinear_least_squares.hpp.
"""

from __future__ import annotations

import math

from ..core.geometry import wrap
from ..core.least_squares import Matrix, Options, Residual, Result, Variable, Vector, optimize
from ..core.types import Point


def bearing_residual(landmark: Point, z: float, sigma: float) -> Residual:
    """Measured minus predicted bearing of one landmark, weighted by 1 / sigma^2."""

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        dx = landmark[0] - values[0][0]
        dy = landmark[1] - values[0][1]
        q = dx * dx + dy * dy
        # At the landmark the bearing is undefined; a zero row leaves the step to the others.
        jacobian = [[0.0, 0.0]] if q == 0.0 else [[-(dy / q), dx / q]]
        return [wrap(z - math.atan2(dy, dx))], [jacobian]

    return Residual((0,), [[1.0 / (sigma * sigma)]], evaluate)


def bearing_cost(
    position: Point, landmarks: list[Point], bearings: list[float], sigma: float
) -> float:
    """F at one position: the surface that the iterations descend."""
    total = 0.0
    for landmark, z in zip(landmarks, bearings, strict=True):
        e = wrap(z - math.atan2(landmark[1] - position[1], landmark[0] - position[0]))
        total += e * e / (sigma * sigma)
    return total


def localize_from_bearings(
    landmarks: list[Point],
    bearings: list[float],
    sigma: float,
    start: Point,
    options: Options | None = None,
) -> Result:
    """Iterate from `start`; the history of the result holds every tried position."""
    residuals = [bearing_residual(p, z, sigma) for p, z in zip(landmarks, bearings, strict=True)]
    return optimize([Variable([start[0], start[1]], 2)], residuals, options)
