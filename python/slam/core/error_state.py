"""Error-state Kalman filter on rotation, position, velocity, IMU biases and gravity.

Mirrors the C++ `core/error_state.hpp`. The estimate x is a point on a manifold, and the
filter keeps the covariance of an 18-dimensional error

    delta = (dtheta, dp, dv, dbg, dba, dg),   x_true = x [+] delta,

where [+] multiplies the rotation by Exp(dtheta) from the right and adds the other parts.
`propagate` integrates IMU samples. `iterated_update` is the iterated update: Gauss-Newton on the
negative log posterior, whose first iteration is the update of the extended Kalman filter
(Bell & Cathey, IEEE TAC 38(2), 1993; Xu & Zhang, RA-L 6(2), 2021, for this state).

A sensor enters only through a function that adds H^T R^-1 H and H^T R^-1 r, so the size of
the solved system does not grow with the number of measurements.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace

from .least_squares import Matrix, Vector, cholesky, solve_cholesky, solve_lower, zeros
from .linalg import congruence, gram_covariance, transposed
from .se3 import multiply, so3_exp, so3_left_jacobian, so3_log, transpose
from .strapdown import (
    ImuBias,
    ImuNoise,
    NavState,
    advance,
    linearize,
    propagate_covariance,
    unbiased_mean,
)
from .types import ImuSample, Rotation, Vec3

DIM = 18
# A remaining variance below this fraction of the original one is rounding noise.
_RANK_TOLERANCE = 1e-12


@dataclass(frozen=True)
class InertialState:
    nav: NavState
    bias: ImuBias
    gravity: Vec3


@dataclass(frozen=True)
class Belief:
    """Estimate and covariance of its error."""

    state: InertialState
    cov: Matrix


@dataclass
class Information:
    """Sums over all measurements at one linearization point: lam = H^T R^-1 H and
    b = H^T R^-1 r with r = z - h(x) and H the derivative of h(x [+] delta) at zero."""

    lam: Matrix
    b: Vector


Measure = Callable[[InertialState], Information]


@dataclass(frozen=True)
class Update:
    belief: Belief
    iterates: tuple[InertialState, ...]  # from the prior mean to the result
    converged: bool


def plus(x: InertialState, d: Vector) -> InertialState:
    """x [+] d"""
    p, v, g, gyro, accel = x.nav.p, x.nav.v, x.gravity, x.bias.gyro, x.bias.accel
    return InertialState(
        NavState(
            multiply(x.nav.r, so3_exp((d[0], d[1], d[2]))),
            (p[0] + d[3], p[1] + d[4], p[2] + d[5]),
            (v[0] + d[6], v[1] + d[7], v[2] + d[8]),
        ),
        ImuBias(
            (gyro[0] + d[9], gyro[1] + d[10], gyro[2] + d[11]),
            (accel[0] + d[12], accel[1] + d[13], accel[2] + d[14]),
        ),
        (g[0] + d[15], g[1] + d[16], g[2] + d[17]),
    )


def minus(y: InertialState, x: InertialState) -> Vector:
    """The d with x [+] d = y."""
    out = list(so3_log(multiply(transpose(x.nav.r), y.nav.r)))
    for a, b in (
        (y.nav.p, x.nav.p), (y.nav.v, x.nav.v), (y.bias.gyro, x.bias.gyro),
        (y.bias.accel, x.bias.accel), (y.gravity, x.gravity),
    ):
        out.extend((a[0] - b[0], a[1] - b[1], a[2] - b[2]))
    return out


def propagate(belief: Belief, a: ImuSample, b: ImuSample, noise: ImuNoise) -> Belief:
    """The belief at the stamp of sample b, given the belief at the stamp of sample a."""
    x = belief.state
    dt = b.stamp - a.stamp
    rate, force = unbiased_mean(a, b, x.bias)
    step = linearize(x.nav.r, rate, force, dt)
    nav = advance(x.nav, rate, force, x.gravity, dt)
    return Belief(replace(x, nav=nav), propagate_covariance(step, belief.cov, noise))


def square_root(p: Matrix) -> Matrix:
    """Lower L with L L^T = p for a positive SEMIdefinite p. A direction without variance
    (a quantity assumed known) gives a zero column."""
    n = len(p)
    low = zeros(n, n)
    for j in range(n):
        s = p[j][j]
        for k in range(j):
            s -= low[j][k] * low[j][k]
        if not s > _RANK_TOLERANCE * p[j][j]:
            continue
        low[j][j] = math.sqrt(s)
        for i in range(j + 1, n):
            s = p[i][j]
            for k in range(j):
                s -= low[i][k] * low[j][k]
            low[i][j] = s / low[j][j]
    return low


def turn_rows(j: Rotation, m: Matrix) -> Matrix:
    """blockdiag(j, I) m"""
    out = [row[:] for row in m]
    for i in range(3):
        for c in range(len(m[0])):
            out[i][c] = j[3 * i] * m[0][c] + j[3 * i + 1] * m[1][c] + j[3 * i + 2] * m[2][c]
    return out


def reset(cov: Matrix, dtheta: Vec3) -> Matrix:
    """The covariance after the estimate absorbed the correction dtheta: G P G^T with
    G = blockdiag(Jr(dtheta), I)."""
    n = len(cov)
    g = so3_left_jacobian((-dtheta[0], -dtheta[1], -dtheta[2]))
    full = turn_rows(g, transposed(turn_rows(g, cov)))
    for r in range(n):
        for c in range(r):
            full[r][c] = full[c][r]
    return full


def _times(m: Matrix, v: Vector) -> Vector:
    out: Vector = []
    for row in m:
        s = 0.0
        for a, b in zip(row, v, strict=True):
            s += a * b
        out.append(s)
    return out


def _solve(root: Matrix, info: Information, back: Vector) -> tuple[Vector, Matrix]:
    """Minimizer of |y|^2 + |r + H back - H L y|^2 with L = `root`, in the form
    delta = L y - back, and its covariance L (I + L^T lam L)^-1 L^T. Unlike a form with the
    inverse of the prior covariance, it also holds for a singular one."""
    n = len(root)
    by_column = transposed(root)
    m = congruence(by_column, info.lam)
    for i in range(n):
        m[i][i] += 1.0
    factor = cholesky(m)
    if factor is None:
        raise ValueError("error state: the information matrix is not finite")
    shifted = _times(info.lam, back)
    y = solve_cholesky(factor, _times(by_column, [info.b[i] + shifted[i] for i in range(n)]))
    moved = _times(root, y)
    cov = gram_covariance([solve_lower(factor, row) for row in root])
    return [moved[i] - back[i] for i in range(n)], cov


def iterated_update(belief: Belief, measure: Measure, iterations: int, tolerance: float) -> Update:
    """At most `iterations` Gauss-Newton steps, stopped when no component of the increment
    exceeds `tolerance`. One iteration is the update of the error-state EKF."""
    root = square_root(belief.cov)
    x = belief.state
    iterates = [x]
    cov = belief.cov
    converged = False
    for _ in range(iterations):
        e = minus(x, belief.state)
        # d(x [+] delta [-] prior) / d(delta) = blockdiag(Jr^-1(e_theta), I) =: J. The prior
        # seen from x has the covariance J^-1 P J^-T and the mean -J^-1 e.
        jr = so3_left_jacobian((-e[0], -e[1], -e[2]))
        back = [row[0] for row in turn_rows(jr, [[v] for v in e])]
        delta, cov = _solve(turn_rows(jr, root), measure(x), back)
        x = plus(x, delta)
        iterates.append(x)
        cov = reset(cov, (delta[0], delta[1], delta[2]))
        converged = max(abs(d) for d in delta) <= tolerance
        if converged:
            break
    return Update(Belief(x, cov), tuple(iterates), converged)
