"""Similarity transforms of space, x_a = s R x_b + t: the alignment of two point sets, and
the residual of a graph whose nodes are similarity transforms.

A map built with one camera has an unknown scale, so two such maps differ by seven degrees
of freedom instead of six. The best transform between matched points has a closed form
(Horn, J. Opt. Soc. Am. A 4(4), 1987; Umeyama, PAMI 13(4), 1991).
C++ mirror: core/similarity.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .least_squares import Matrix, Residual, Variable, Vector, zeros
from .linalg import flat3, nearest_rotation
from .se3 import (
    multiply,
    rotate,
    skew,
    so3_exp,
    so3_left_jacobian_inverse,
    so3_log,
    transpose,
)
from .types import Pose3, Rotation, Vec3


@dataclass(frozen=True)
class Similarity3:
    """x_a = s r x_b + t."""

    s: float
    r: Rotation
    t: Vec3


def act(a: Similarity3, p: Vec3) -> Vec3:
    x, y, z = rotate(a.r, p)
    return (a.s * x + a.t[0], a.s * y + a.t[1], a.s * z + a.t[2])


def rigid(a: Similarity3) -> Pose3:
    """The pose with the same rotation and translation."""
    return Pose3(a.r, a.t)


def from_pose(a: Pose3) -> Similarity3:
    return Similarity3(1.0, a.r, a.t)


def compose(a: Similarity3, b: Similarity3) -> Similarity3:
    return Similarity3(a.s * b.s, multiply(a.r, b.r), act(a, b.t))


def inverse(a: Similarity3) -> Similarity3:
    s, r = 1.0 / a.s, transpose(a.r)
    x, y, z = rotate(r, a.t)
    return Similarity3(s, r, (-s * x, -s * y, -s * z))


def _mean(points: Sequence[Vec3]) -> Vec3:
    x = y = z = 0.0
    for p in points:
        x += p[0]
        y += p[1]
        z += p[2]
    n = len(points)
    return (x / n, y / n, z / n)


def align_points(
    source: Sequence[Vec3], target: Sequence[Vec3], with_scale: bool
) -> Similarity3:
    """The transform that minimizes sum |target_i - (s R source_i + t)|^2, with s = 1
    unless `with_scale`. Three pairs that are not collinear determine it."""
    a, b = _mean(source), _mean(target)
    h = zeros(3, 3)
    spread = 0.0
    for p, q in zip(source, target, strict=True):
        x = (p[0] - a[0], p[1] - a[1], p[2] - a[2])
        for r in range(3):
            for c in range(3):
                h[r][c] += (q[r] - b[r]) * x[c]
        spread += x[0] * x[0] + x[1] * x[1] + x[2] * x[2]
    turn = nearest_rotation(flat3(h))
    s = 1.0
    if with_scale and spread > 0.0:
        overlap = 0.0
        for r in range(3):
            for c in range(3):
                overlap += turn[3 * r + c] * h[r][c]
        s = overlap / spread
    moved = rotate(turn, a)
    return Similarity3(s, turn, (b[0] - s * moved[0], b[1] - s * moved[1], b[2] - s * moved[2]))


# --- similarity transforms as variables ---

# Increment (rho, phi, sigma): S becomes S o (exp(sigma), Exp(phi), rho).
DOF = 7


def _to_value(a: Similarity3) -> Vector:
    return [a.s, *a.r, *a.t]


def to_similarity(value: Vector) -> Similarity3:
    s, a, b, c, d, e, f, g, h, i, x, y, z = value
    return Similarity3(s, (a, b, c, d, e, f, g, h, i), (x, y, z))


def _retract(value: Vector, delta: Vector) -> Vector:
    step = Similarity3(
        math.exp(delta[6]) if len(delta) == DOF else 1.0,
        so3_exp((delta[3], delta[4], delta[5])),
        (delta[0], delta[1], delta[2]),
    )
    return _to_value(compose(to_similarity(value), step))


def similarity_variable(
    a: Similarity3, fixed: bool = False, with_scale: bool = True
) -> Variable:
    """Without scale the increment has only its first six entries and s stays as it is."""
    return Variable(_to_value(a), DOF if with_scale else DOF - 1, _retract, fixed)


def relative_similarity_residual(
    i: int, j: int, measured: Similarity3, information: Matrix, with_scale: bool = True
) -> Residual:
    """The error transform E = Z^-1 S_i^-1 S_j of an edge, as (translation of E, Log of its
    rotation, log of its scale). It vanishes exactly when the nodes agree with Z. Without
    scale the last row and column are left out."""
    back = inverse(measured)
    dof = DOF if with_scale else DOF - 1

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        between = compose(inverse(to_similarity(values[0])), to_similarity(values[1]))
        e = compose(back, between)
        turn = so3_log(e.r)
        # Log(R Exp(d)) = Log(R) + J_r^-1 d, and J_r(phi) = J_l(-phi).
        jr = so3_left_jacobian_inverse((-turn[0], -turn[1], -turn[2]))
        lever = multiply(back.r, skew(between.t))
        along = rotate(back.r, between.t)
        by_turn = multiply(jr, transpose(between.r))
        by_i, by_j = zeros(dof, dof), zeros(dof, dof)
        for r in range(3):
            for c in range(3):
                by_i[r][c] = -back.s * back.r[3 * r + c]
                by_i[r][3 + c] = back.s * lever[3 * r + c]
                by_i[3 + r][3 + c] = -by_turn[3 * r + c]
                by_j[r][c] = e.s * e.r[3 * r + c]
                by_j[3 + r][3 + c] = jr[3 * r + c]
            if with_scale:
                by_i[r][6] = -back.s * along[r]
        error = [*e.t, *turn]
        if with_scale:
            by_i[6][6], by_j[6][6] = -1.0, 1.0
            error.append(math.log(e.s))
        return error, [by_i, by_j]

    return Residual((i, j), information, evaluate)
