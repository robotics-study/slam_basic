"""Direct linear transformation: a projective map from point pairs, as the null vector of
a homogeneous linear system.

Each pair (p, q) of a plane gives two equations that are linear in the entries of the
homography H with q ~ H p. The coordinates are first shifted and scaled (Hartley, PAMI
19(6), 1997), because the columns of the system would otherwise differ by orders of
magnitude. C++ mirror: slam/visual_geometry/dlt.hpp.
"""

from __future__ import annotations

import math

from ..core.linalg import null_vector
from ..core.se3 import multiply, rotate
from ..core.types import Point, Rotation

# Any 3x3 matrix, row-major: homographies, essential and fundamental matrices.
Mat3 = Rotation


def normalizing_transform(points: list[Point]) -> tuple[float, float, float]:
    """(s, mx, my) of the similarity x -> s (x - m) that moves the centroid to the origin
    and makes the mean distance from it sqrt(2)."""
    mx = my = 0.0
    for x, y in points:
        mx += x
        my += y
    mx /= len(points)
    my /= len(points)
    spread = 0.0
    for x, y in points:
        spread += math.sqrt((x - mx) * (x - mx) + (y - my) * (y - my))
    # Coincident points have no spread; any scale is as good as another.
    return (1.0 if spread == 0.0 else math.sqrt(2.0) * len(points) / spread, mx, my)


def normalized(points: list[Point], similarity: tuple[float, float, float]) -> list[Point]:
    s, mx, my = similarity
    return [(s * (x - mx), s * (y - my)) for x, y in points]


def similarity_matrix(similarity: tuple[float, float, float]) -> Mat3:
    s, mx, my = similarity
    return (s, 0.0, -s * mx, 0.0, s, -s * my, 0.0, 0.0, 1.0)


def unit_norm(m: Mat3) -> Mat3:
    """The representative of a homogeneous matrix with Frobenius norm 1."""
    total = 0.0
    for x in m:
        total += x * x
    n = math.sqrt(total)
    return (m[0] / n, m[1] / n, m[2] / n, m[3] / n, m[4] / n, m[5] / n, m[6] / n, m[7] / n,
            m[8] / n)


def transfer(h: Mat3, p: Point) -> Point:
    """The point H p in inhomogeneous coordinates."""
    x, y, w = rotate(h, (p[0], p[1], 1.0))
    return (x / w, y / w)


def homography(source: list[Point], target: list[Point]) -> Mat3:
    """H with target ~ H source from at least four pairs, no three collinear. Minimizes
    the algebraic error; unit Frobenius norm, positive depth at the first point."""
    ts, tt = normalizing_transform(source), normalizing_transform(target)
    rows: list[list[float]] = []
    for (x, y), (u, v) in zip(normalized(source, ts), normalized(target, tt), strict=True):
        rows.append([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u])
        rows.append([0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, -v])
    h = null_vector(rows)
    core: Mat3 = (h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8])
    s, mx, my = tt
    undo: Mat3 = (1.0 / s, 0.0, mx, 0.0, 1.0 / s, my, 0.0, 0.0, 1.0)
    full = unit_norm(multiply(multiply(undo, core), similarity_matrix(ts)))
    depth = full[6] * source[0][0] + full[7] * source[0][1] + full[8]
    if depth >= 0.0:
        return full
    return (-full[0], -full[1], -full[2], -full[3], -full[4], -full[5], -full[6], -full[7],
            -full[8])
