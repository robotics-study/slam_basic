"""Small dense matrix routines: products, singular value decomposition, null vectors.

The estimation problems of visual geometry end in a homogeneous system A x = 0 or in the
nearest matrix with a prescribed structure, and both are read off a singular value
decomposition. A library routine would not give the same doubles in Python and C++, so
the decomposition is written out: one-sided Jacobi rotations (Hestenes, J. SIAM 6(1),
1958) use only +, -, *, / and sqrt, all of which IEEE 754 rounds identically everywhere.
Sums run in ascending index order and start at 0.0. C++ mirror: core/linalg.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .least_squares import Matrix, Vector, cholesky, householder_qr, solve_lower, zeros
from .types import Rotation

# Cosine of the angle between two columns below which they count as orthogonal, and size
# of a column, relative to the whole matrix, below which it is rounding noise.
_NEGLIGIBLE = 1e-15
# Quadratic convergence needs fewer than ten sweeps. The bound only guards against input
# that is not finite.
_MAX_SWEEPS = 40


def transposed(a: Matrix) -> Matrix:
    return [[a[r][c] for r in range(len(a))] for c in range(len(a[0]))]


def matmul(a: Matrix, b: Matrix) -> Matrix:
    out = zeros(len(a), len(b[0]))
    for r in range(len(a)):
        for c in range(len(b[0])):
            for k in range(len(b)):
                out[r][c] += a[r][k] * b[k][c]
    return out


def congruence(j: Matrix, p: Matrix) -> Matrix:
    """J P J^T, the covariance P seen through the Jacobian J. The upper triangle is
    computed and copied, so the result is symmetric."""
    n = len(j)
    jp = matmul(j, p)
    out = zeros(n, n)
    for r in range(n):
        for c in range(r, n):
            for k in range(len(p)):
                out[r][c] += jp[r][k] * j[c][k]
            out[c][r] = out[r][c]
    return out


def gram_covariance(rows: Matrix) -> Matrix:
    """A A^T for the matrix with the given rows, exactly symmetric."""
    n = len(rows)
    out = zeros(n, n)
    for r in range(n):
        for c in range(r, n):
            s = 0.0
            for a, b in zip(rows[r], rows[c], strict=True):
                s += a * b
            out[r][c] = out[c][r] = s
    return out


def spd_inverse(a: Matrix) -> Matrix:
    """Inverse of a symmetric positive definite matrix."""
    n = len(a)
    low = cholesky(a)
    if low is None:
        raise ValueError("inverse: the matrix is not positive definite")
    unit = [[1.0 if r == c else 0.0 for c in range(n)] for r in range(n)]
    return gram_covariance([solve_lower(low, e) for e in unit])


def rows3(m: Rotation) -> Matrix:
    """The row-major 3x3 array as a list of rows."""
    return [list(m[0:3]), list(m[3:6]), list(m[6:9])]


def flat3(m: Matrix) -> Rotation:
    return (
        m[0][0], m[0][1], m[0][2],
        m[1][0], m[1][1], m[1][2],
        m[2][0], m[2][1], m[2][2],
    )


def determinant(m: Rotation) -> float:
    return (
        m[0] * (m[4] * m[8] - m[5] * m[7])
        - m[1] * (m[3] * m[8] - m[5] * m[6])
        + m[2] * (m[3] * m[7] - m[4] * m[6])
    )


@dataclass(frozen=True)
class Svd:
    """a = u diag(s) v^T for an m x n matrix. `s` has n entries in descending order, `v`
    is n x n, and `u` is m x min(m, n). Singular vectors are the columns. Entries of `s`
    beyond the rank are rounding noise or zero, and their columns in `u` complete an
    orthonormal set."""

    u: Matrix
    s: Vector
    v: Matrix


def _dot(x: Vector, y: Vector) -> float:
    total = 0.0
    for a, b in zip(x, y, strict=True):
        total += a * b
    return total


def _rotate(x: Vector, y: Vector, c: float, s: float) -> None:
    for i in range(len(x)):
        xi = x[i]
        yi = y[i]
        x[i] = c * xi - s * yi
        y[i] = s * xi + c * yi


def _complete(basis: list[Vector], size: int) -> Vector:
    """A unit vector orthogonal to `basis`: the coordinate axis that the basis covers
    least, made orthogonal twice because one pass loses digits."""
    best, covered = 0, math.inf
    for i in range(size):
        weight = 0.0
        for b in basis:
            weight += b[i] * b[i]
        if weight < covered:
            best, covered = i, weight
    out = [1.0 if i == best else 0.0 for i in range(size)]
    for _ in range(2):
        for b in basis:
            along = _dot(b, out)
            for i in range(size):
                out[i] -= along * b[i]
    norm = math.sqrt(_dot(out, out))
    return [x / norm for x in out]


def svd(a: Matrix) -> Svd:
    """Rotate pairs of columns until all are orthogonal. The columns are then u_j s_j, and
    the product of the rotations is v."""
    m, n = len(a), len(a[0])
    w = transposed(a)
    v = [[1.0 if i == j else 0.0 for i in range(n)] for j in range(n)]
    total = 0.0
    for column in w:
        total += _dot(column, column)
    noise = _NEGLIGIBLE * _NEGLIGIBLE * total
    for _ in range(_MAX_SWEEPS):
        rotated = False
        for p in range(n - 1):
            for q in range(p + 1, n):
                alpha = _dot(w[p], w[p])
                beta = _dot(w[q], w[q])
                gamma = _dot(w[p], w[q])
                if alpha <= noise or beta <= noise:
                    continue
                if abs(gamma) <= _NEGLIGIBLE * math.sqrt(alpha) * math.sqrt(beta):
                    continue
                rotated = True
                tau = (beta - alpha) / (2.0 * gamma)
                root = math.sqrt(1.0 + tau * tau)
                t = 1.0 / (tau + root) if tau >= 0.0 else -1.0 / (root - tau)
                c = 1.0 / math.sqrt(1.0 + t * t)
                _rotate(w[p], w[q], c, c * t)
                _rotate(v[p], v[q], c, c * t)
        if not rotated:
            break
    size = [math.sqrt(_dot(column, column)) for column in w]
    order = sorted(range(n), key=lambda j: -size[j])
    s = [size[j] for j in order]
    left: list[Vector] = []
    for k in range(min(m, n)):
        if s[k] * s[k] <= noise:
            left.append(_complete(left, m))
        else:
            left.append([x / s[k] for x in w[order[k]]])
    return Svd(transposed(left), s, transposed([v[j] for j in order]))


def singular_values(a: Matrix) -> Vector:
    """Descending. Rows beyond the number of columns are first folded into a triangle,
    which keeps the cost of a long system linear in its rows."""
    return _folded(a).s


def null_space(a: Matrix, k: int) -> list[Vector]:
    """The right singular vectors of the k smallest singular values, smallest first."""
    v = _folded(a).v
    return [[row[len(v) - 1 - j] for row in v] for j in range(k)]


def null_vector(a: Matrix) -> Vector:
    """The unit x that minimizes |a x|: the right singular vector of the smallest
    singular value. For a system with fewer rows than columns, one solution of a x = 0."""
    return null_space(a, 1)[0]


def _folded(a: Matrix) -> Svd:
    if len(a) > len(a[0]):
        a = householder_qr(a, [0.0] * len(a))[0]
    return svd(a)


def nearest_rotation(m: Rotation) -> Rotation:
    """The rotation R that minimizes the Frobenius norm |R - m|: u diag(1, 1, d) v^T with
    d = det(u v^T), which excludes reflections."""
    f = svd(rows3(m))
    vt = transposed(f.v)
    d = determinant(flat3(matmul(f.u, vt)))
    sign = 1.0 if d >= 0.0 else -1.0
    vt[2] = [sign * x for x in vt[2]]
    return flat3(matmul(f.u, vt))
