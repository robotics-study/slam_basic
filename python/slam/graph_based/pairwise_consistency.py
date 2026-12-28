"""Pairwise consistent measurement set maximization (Mangelson et al., ICRA 2018).

Two loop closures are consistent if the loop they form with the odometry between their
end points returns to its start within the covariance of that loop. The largest set in
which every pair is consistent is a maximum clique of the consistency graph. It is
selected before the optimization and does not depend on an initial guess.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.geometry import pose_compose, pose_minus
from ..core.least_squares import Matrix, Vector, cholesky, solve_lower, zeros
from ..core.types import Pose, Twist

_ORIGIN = Pose(0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Loop:
    """A loop closure: the measured pose `d` of node j in the frame of node i."""

    i: int
    j: int
    d: Twist


@dataclass(frozen=True)
class Relative:
    """A relative pose with the covariance of its three components."""

    mean: Pose
    covariance: Matrix


def _propagate(jacobian: Matrix, covariance: Matrix) -> Matrix:
    """J C J'."""
    jc = zeros(3, 3)
    for r in range(3):
        for c in range(3):
            s = 0.0
            for k in range(3):
                s += jacobian[r][k] * covariance[k][c]
            jc[r][c] = s
    out = zeros(3, 3)
    for r in range(3):
        for c in range(3):
            s = 0.0
            for k in range(3):
                s += jc[r][k] * jacobian[c][k]
            out[r][c] = s
    return out


def compound(a: Relative, b: Relative) -> Relative:
    """a (+) b of two independent relative poses, covariance to first order (Smith,
    Self & Cheeseman, 1990)."""
    c = math.cos(a.mean.theta)
    s = math.sin(a.mean.theta)
    dx, dy = b.mean.x, b.mean.y
    left = _propagate(
        [[1.0, 0.0, -s * dx - c * dy], [0.0, 1.0, c * dx - s * dy], [0.0, 0.0, 1.0]],
        a.covariance,
    )
    right = _propagate([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], b.covariance)
    mean = pose_compose(a.mean, Twist(dx, dy, b.mean.theta))
    return Relative(mean, [[left[r][k] + right[r][k] for k in range(3)] for r in range(3)])


def inverse(a: Relative) -> Relative:
    """(-) a: the frame of the origin seen from a."""
    c = math.cos(a.mean.theta)
    s = math.sin(a.mean.theta)
    d = pose_minus(a.mean, _ORIGIN)
    jacobian = [[-c, -s, d.dy], [s, -c, -d.dx], [0.0, 0.0, -1.0]]
    return Relative(Pose(d.dx, d.dy, d.dtheta), _propagate(jacobian, a.covariance))


class Odometry:
    """Composed odometry between any two nodes, propagated once per start node."""

    def __init__(self, steps: Sequence[Twist], covariance: Matrix) -> None:
        self._steps = [Relative(Pose(u.dx, u.dy, u.dtheta), covariance) for u in steps]
        self._from: dict[int, list[Relative]] = {}

    def between(self, i: int, j: int) -> Relative:
        if i > j:
            return inverse(self.between(j, i))
        reached = self._from.setdefault(i, [Relative(_ORIGIN, zeros(3, 3))])
        while len(reached) <= j - i:
            reached.append(compound(reached[-1], self._steps[i + len(reached) - 1]))
        return reached[j - i]


def loop_error(a: Loop, b: Loop, odometry: Odometry, covariance: Matrix) -> float:
    """Squared Mahalanobis norm of (-)z_a (+) x(a.i, b.i) (+) z_b (+) x(b.j, a.j), which is
    zero for error-free measurements and chi-square distributed with 3 degrees of freedom
    for correct ones."""
    za = Relative(pose_compose(_ORIGIN, a.d), covariance)
    zb = Relative(pose_compose(_ORIGIN, b.d), covariance)
    around = compound(inverse(za), odometry.between(a.i, b.i))
    around = compound(compound(around, zb), odometry.between(b.j, a.j))
    low = cholesky(around.covariance)
    if low is None:
        return math.inf
    residual: Vector = [around.mean.x, around.mean.y, around.mean.theta]
    s = 0.0
    for v in solve_lower(low, residual):
        s += v * v
    return s


def maximum_clique(adjacent: list[list[bool]]) -> list[int]:
    """Largest set of mutually adjacent vertices, ascending. Branch and bound: a greedy
    coloring of the candidates bounds the clique they can add, because vertices of one
    color are pairwise not adjacent (Tomita & Seki, 2003)."""
    best: list[int] = []

    def colored(candidates: list[int]) -> list[tuple[int, int]]:
        """(vertex, number of colors used up to it), colors ascending."""
        out: list[tuple[int, int]] = []
        rest = candidates
        color = 0
        while rest:
            color += 1
            members: list[int] = []
            later: list[int] = []
            for v in rest:
                if any(adjacent[v][u] for u in members):
                    later.append(v)
                else:
                    members.append(v)
            out += [(v, color) for v in members]
            rest = later
        return out

    def expand(clique: list[int], candidates: list[int]) -> None:
        nonlocal best
        if len(clique) > len(best):
            best = clique
        order = colored(candidates)
        remaining = set(candidates)
        for v, color in reversed(order):
            if len(clique) + color <= len(best):
                return
            remaining.discard(v)
            expand([*clique, v], [u for u in candidates if u in remaining and adjacent[v][u]])

    expand([], list(range(len(adjacent))))
    return sorted(best)


def consistent_set(
    loops: Sequence[Loop], odometry: Odometry, covariance: Matrix, threshold: float
) -> list[int]:
    """Indices of the largest pairwise consistent subset of the loop closures."""
    n = len(loops)
    adjacent = [[False] * n for _ in range(n)]
    for a in range(n):
        for b in range(a + 1, n):
            ok = loop_error(loops[a], loops[b], odometry, covariance) <= threshold
            adjacent[a][b] = adjacent[b][a] = ok
    return maximum_clique(adjacent)
