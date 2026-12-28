"""Building blocks for the alignment of 3D point clouds: the shape of the neighborhood of a
point, the normal equations of a rigid alignment, and their solution when the data do not
determine every direction.

Mirrors the C++ `core/alignment.hpp`. The clouds are numpy arrays with one row per point.
Only +, -, *, / and sqrt touch them, and sums run over the rows in ascending order, so the
results are bit-identical to the loops of C++.

A pose is updated on the left, T <- Exp(xi) T with xi = (rho, phi), so a transformed point y
moves by rho + phi x y to first order: de/dxi = [I, -[y]_x] for the error e = y - q.
Symmetric 3x3 matrices are stored as the six entries xx, xy, xz, yy, yz, zz.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .least_squares import Matrix, Vector
from .linalg import svd
from .se3 import se3_exp
from .types import Pose3

Floats = NDArray[np.float64]
Ints = NDArray[np.int64]

# Cyclic Jacobi converges quadratically; six sweeps reach rounding error for 3x3 matrices.
_SWEEPS = 6


def _total(rows: Floats) -> Floats:
    """Sum over the first axis from the first row to the last. np.sum pairs its terms."""
    if not len(rows):
        return np.zeros(rows.shape[1:])
    out: Floats = np.cumsum(rows, axis=0)[-1] + 0.0
    return out


def moved(pose: Pose3, points: Floats) -> Floats:
    """The points mapped by the pose."""
    return turned(pose, points) + np.array(pose.t)


def turned(pose: Pose3, vectors: Floats) -> Floats:
    """The vectors (normals, directions) rotated by the pose."""
    r = pose.r
    x, y, z = vectors[:, 0], vectors[:, 1], vectors[:, 2]
    return np.stack([r[3 * k] * x + r[3 * k + 1] * y + r[3 * k + 2] * z for k in range(3)], axis=1)


@dataclass(frozen=True, eq=False)
class Shapes:
    """Mean and principal axes of m neighborhoods. `values` are the eigenvalues of the
    covariance in descending order and `axes[:, k]` is the unit eigenvector of the k-th: the
    first is the direction of a line, the last the normal of a plane."""

    mean: Floats  # (m, 3)
    values: Floats  # (m, 3)
    axes: Floats  # (m, 3, 3)


def shapes(points: Floats, neighbors: Ints) -> Shapes:
    """The neighborhoods whose members are the rows `neighbors` (m, k) of `points`."""
    k = float(neighbors.shape[1])
    members = points[neighbors].transpose(1, 0, 2)  # (k, m, 3)
    mean = _total(members) / k
    d = members - mean
    covariance = _total(np.stack([
        d[..., 0] * d[..., 0], d[..., 0] * d[..., 1], d[..., 0] * d[..., 2],
        d[..., 1] * d[..., 1], d[..., 1] * d[..., 2], d[..., 2] * d[..., 2],
    ], axis=-1)) / k
    values, axes = symmetric_eigen(covariance)
    return Shapes(mean, values, axes)


def symmetric_eigen(m: Floats) -> tuple[Floats, Floats]:
    """Eigenvalues (n, 3), descending, and eigenvectors (n, 3, 3), one per row, of n
    symmetric matrices given by six entries each (cyclic Jacobi rotations)."""
    n = len(m)
    a = m[:, [0, 1, 2, 1, 3, 4, 2, 4, 5]].reshape(n, 3, 3).copy()
    v = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
    # A vanishing off-diagonal entry makes tau infinite or undefined; it needs no rotation.
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        for _ in range(_SWEEPS):
            for p, q in ((0, 1), (0, 2), (1, 2)):
                off = a[:, p, q].copy()
                tau = (a[:, q, q] - a[:, p, p]) / (2.0 * off)
                root = np.sqrt(1.0 + tau * tau)
                t = np.where(tau >= 0.0, 1.0 / (tau + root), -1.0 / (root - tau))
                t = np.where(off == 0.0, 0.0, t)
                c = 1.0 / np.sqrt(1.0 + t * t)
                s = c * t
                o = 3 - p - q
                ap, aq = a[:, o, p].copy(), a[:, o, q].copy()
                a[:, o, p] = a[:, p, o] = c * ap - s * aq
                a[:, o, q] = a[:, q, o] = s * ap + c * aq
                a[:, p, p] -= t * off
                a[:, q, q] += t * off
                a[:, p, q] = a[:, q, p] = 0.0
                vp, vq = v[:, p].copy(), v[:, q].copy()
                v[:, p] = c[:, None] * vp - s[:, None] * vq
                v[:, q] = s[:, None] * vp + c[:, None] * vq
    values = np.stack([a[:, 0, 0], a[:, 1, 1], a[:, 2, 2]], axis=1)
    order = np.argsort(-values, axis=1, kind="stable")
    return (
        np.take_along_axis(values, order, axis=1),
        np.take_along_axis(v, order[:, :, None], axis=1),
    )


def outer(n: Floats) -> Floats:
    """n n^T for every row, six entries each."""
    x, y, z = n[:, 0], n[:, 1], n[:, 2]
    return np.stack([x * x, x * y, x * z, y * y, y * z, z * z], axis=1)


def symmetric_inverse(m: Floats) -> Floats:
    """Inverse of every symmetric matrix, by cofactors."""
    a, b, c, d, e, f = (m[:, k] for k in range(6))
    aa, ab, ac = d * f - e * e, c * e - b * f, b * e - c * d
    det = a * aa + b * ab + c * ac
    entries = [aa, ab, ac, a * f - c * c, b * c - a * e, a * d - b * b]
    return np.stack(entries, axis=1) / det[:, None]


def _apply(m: Floats, x: Floats) -> Floats:
    a, b, c, d, e, f = (m[:, k] for k in range(6))
    u, v, w = x[:, 0], x[:, 1], x[:, 2]
    return np.stack(
        [a * u + b * v + c * w, b * u + d * v + e * w, c * u + e * v + f * w], axis=1
    )


def squared_errors(e: Floats, m: Floats) -> Floats:
    """e^T M e for every pair."""
    f = _apply(m, e)
    return e[:, 0] * f[:, 0] + e[:, 1] * f[:, 1] + e[:, 2] * f[:, 2]


def _crossed(y: Floats, x: Floats) -> Floats:
    return np.stack([
        y[:, 1] * x[:, 2] - y[:, 2] * x[:, 1],
        y[:, 2] * x[:, 0] - y[:, 0] * x[:, 2],
        y[:, 0] * x[:, 1] - y[:, 1] * x[:, 0],
    ], axis=1)


def normal_equations(y: Floats, e: Floats, m: Floats, w: Floats) -> tuple[Matrix, Vector]:
    """H = sum w J^T M J and b = sum w J^T M e with J = [I, -[y]_x].

    `y` are the transformed points, `e` their errors, `m` the information matrix of each
    error and `w` its weight."""
    scaled = w[:, None] * m
    force = _apply(scaled, e)
    # Column c of -M [y]_x is y x (row c of M); the lower right block is [y]_x M [y]_x^T.
    rows = [scaled[:, [0, 1, 2]], scaled[:, [1, 3, 4]], scaled[:, [2, 4, 5]]]
    corner = [_crossed(y, row) for row in rows]  # corner[r][:, c] = (M [y]_x^T)[r, c]
    lower = [_crossed(y, np.stack([block[:, c] for block in corner], axis=1)) for c in range(3)]
    total = _total(np.concatenate(
        [scaled, *corner, lower[0], lower[1][:, 1:], lower[2][:, 2:],
         force, _crossed(y, force)], axis=1,
    )).tolist()
    h = [[0.0] * 6 for _ in range(6)]
    for k, (r, c) in enumerate(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
        h[r][c] = h[c][r] = total[k]
        h[r + 3][c + 3] = h[c + 3][r + 3] = total[15 + k]
    for r in range(3):
        for c in range(3):
            h[r][c + 3] = h[c + 3][r] = total[6 + 3 * r + c]
    return h, total[21:27]


def solve_determined(h: Matrix, b: Vector, minimum: float = 0.0) -> tuple[Vector, int]:
    """The step x of H x = -b inside the span of the eigenvectors of H whose eigenvalue
    exceeds `minimum`, and the number of those eigenvectors. Along the others the step is
    zero, so the pose keeps its initial value there (Zhang, Kaess & Singh, ICRA 2016)."""
    factors = svd(h)
    n = len(b)
    # Relative to the largest eigenvalue, below this only rounding noise is left.
    floor = max(minimum, 1e-12 * factors.s[0])
    x = [0.0] * n
    rank = 0
    for k in range(n):
        if factors.s[k] <= floor:
            break
        rank += 1
        along = 0.0
        for i in range(n):
            along += factors.v[i][k] * b[i]
        for i in range(n):
            x[i] -= factors.v[i][k] * (along / factors.s[k])
    return x, rank


def step_pose(x: Vector) -> Pose3:
    """Exp(x) of a step x = (rho, phi)."""
    return se3_exp((x[0], x[1], x[2]), (x[3], x[4], x[5]))


def cauchy_weights(square: Floats, threshold: float) -> Floats:
    """1 / (1 + s / threshold), the weights that iteratively reweighted least squares gives
    to squared errors s under the Cauchy loss."""
    return 1.0 / (1.0 + square / threshold)
