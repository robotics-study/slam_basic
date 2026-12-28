"""IMU preintegration: the samples between two states as one factor.

Mirrors the C++ `core/preintegration.hpp`. The relative increments (dR, dp, dv) are the
strapdown integration of the samples started at the identity without gravity, so they do
not depend on the start state (Lupton & Sukkarieh, IEEE T-RO 28(1), 2012; Forster et al.,
IEEE T-RO 33(1), 2017). They do depend on the bias estimate, which enters through its
first-order effect as long as the estimate stays close to the one used here.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from .least_squares import Matrix, Residual, Variable, Vector, zeros
from .linalg import rows3, spd_inverse
from .se3 import (
    multiply,
    rotate,
    skew,
    so3_exp,
    so3_left_jacobian,
    so3_left_jacobian_inverse,
    so3_log,
    transpose,
)
from .strapdown import (
    ZERO,
    ImuBias,
    ImuNoise,
    NavState,
    advance,
    apply_transition,
    linearize,
    propagate_covariance,
    unbiased_mean,
)
from .types import ImuSample, Rotation, Vec3


@dataclass(frozen=True)
class Preintegrated:
    """`increment` holds (dR, dp, dv) for the bias `bias`. `by_bias` is the 9x6 derivative of
    its error (dtheta, dp, dv) with respect to (gyro bias, accel bias), and `cov` the 15x15
    covariance of (dtheta, dp, dv, dbg, dba)."""

    dt: float
    bias: ImuBias
    increment: NavState
    by_bias: Matrix
    cov: Matrix


def preintegrate(samples: Sequence[ImuSample], bias: ImuBias, noise: ImuNoise) -> Preintegrated:
    increment = NavState()
    cov = zeros(15, 15)
    # The columns of the transition matrix that belong to the biases.
    phi = zeros(15, 6)
    for i in range(6):
        phi[9 + i][i] = 1.0
    for a, b in zip(samples, samples[1:], strict=False):
        dt = b.stamp - a.stamp
        rate, force = unbiased_mean(a, b, bias)
        step = linearize(increment.r, rate, force, dt)
        cov = propagate_covariance(step, cov, noise)
        phi = apply_transition(step, phi)
        increment = advance(increment, rate, force, ZERO, dt)
    return Preintegrated(
        samples[-1].stamp - samples[0].stamp, bias, increment, phi[:9], cov
    )


def bias_offset(pre: Preintegrated, bias: ImuBias) -> Vector:
    """The first-order change (dtheta, dp, dv) of the increment when the bias changes."""
    d = [bias.gyro[i] - pre.bias.gyro[i] for i in range(3)]
    d += [bias.accel[i] - pre.bias.accel[i] for i in range(3)]
    out: Vector = []
    for row in pre.by_bias:
        s = 0.0
        for k in range(6):
            s += row[k] * d[k]
        out.append(s)
    return out


def corrected(pre: Preintegrated, bias: ImuBias) -> NavState:
    """The increment for another bias, without integrating again."""
    c = bias_offset(pre, bias)
    p, v = pre.increment.p, pre.increment.v
    return NavState(
        multiply(pre.increment.r, so3_exp((c[0], c[1], c[2]))),
        (p[0] + c[3], p[1] + c[4], p[2] + c[5]),
        (v[0] + c[6], v[1] + c[7], v[2] + c[8]),
    )


def predict(start: NavState, pre: Preintegrated, bias: ImuBias, gravity: Vec3) -> NavState:
    """The state after the interval, from the state before it."""
    d = corrected(pre, bias)
    dt = pre.dt
    dp, dv = rotate(start.r, d.p), rotate(start.r, d.v)
    p, v = start.p, start.v
    half = 0.5 * dt * dt
    return NavState(
        multiply(start.r, d.r),
        (
            p[0] + dt * v[0] + half * gravity[0] + dp[0],
            p[1] + dt * v[1] + half * gravity[1] + dp[1],
            p[2] + dt * v[2] + half * gravity[2] + dp[2],
        ),
        (
            v[0] + dt * gravity[0] + dv[0],
            v[1] + dt * gravity[1] + dv[1],
            v[2] + dt * gravity[2] + dv[2],
        ),
    )


def _set(out: Matrix, row: int, column: int, sign: float, block: Rotation) -> None:
    for r, values in enumerate(rows3(block)):
        for c, value in enumerate(values):
            out[row + r][column + c] = sign * value


def imu_factor(
    pre: Preintegrated, si: NavState, bi: ImuBias, sj: NavState, bj: ImuBias, gravity: Vec3
) -> tuple[Vector, Matrix, Matrix]:
    """Error of the measurement and its Jacobians with respect to the errors
    (dtheta, dp, dv, dbg, dba) of the two states. The first nine rows compare the motion
    between the states with the increment, the last six the two biases. In the noise-free
    case the error is zero, and its covariance is `pre.cov`."""
    dt = pre.dt
    half = 0.5 * dt * dt
    d = corrected(pre, bi)
    back = transpose(si.r)
    dv = rotate(back, (
        sj.v[0] - si.v[0] - dt * gravity[0],
        sj.v[1] - si.v[1] - dt * gravity[1],
        sj.v[2] - si.v[2] - dt * gravity[2],
    ))
    dp = rotate(back, (
        sj.p[0] - si.p[0] - dt * si.v[0] - half * gravity[0],
        sj.p[1] - si.p[1] - dt * si.v[1] - half * gravity[1],
        sj.p[2] - si.p[2] - dt * si.v[2] - half * gravity[2],
    ))
    relative = multiply(back, sj.r)
    turn = so3_log(multiply(transpose(d.r), relative))
    error: Vector = [
        *turn,
        dp[0] - d.p[0], dp[1] - d.p[1], dp[2] - d.p[2],
        dv[0] - d.v[0], dv[1] - d.v[1], dv[2] - d.v[2],
        bj.gyro[0] - bi.gyro[0], bj.gyro[1] - bi.gyro[1], bj.gyro[2] - bi.gyro[2],
        bj.accel[0] - bi.accel[0], bj.accel[1] - bi.accel[1], bj.accel[2] - bi.accel[2],
    ]
    by_i, by_j = zeros(15, 15), zeros(15, 15)
    right_inverse = so3_left_jacobian_inverse((-turn[0], -turn[1], -turn[2]))
    _set(by_i, 0, 0, -1.0, multiply(right_inverse, transpose(relative)))
    _set(by_j, 0, 0, 1.0, right_inverse)
    _set(by_i, 3, 0, 1.0, skew(dp))
    _set(by_i, 3, 3, -1.0, back)
    _set(by_i, 3, 6, -dt, back)
    _set(by_j, 3, 3, 1.0, back)
    _set(by_i, 6, 0, 1.0, skew(dv))
    _set(by_i, 6, 6, -1.0, back)
    _set(by_j, 6, 6, 1.0, back)
    # The correction c turns dR by Exp(c), and Log(Exp(c + e)^-1 X) moves by
    # -Jr^-1(turn) X^T Jr(c) e with X the rest of the product.
    c = bias_offset(pre, bi)
    chain = multiply(
        multiply(right_inverse, transpose(so3_exp(turn))),
        so3_left_jacobian((-c[0], -c[1], -c[2])),
    )
    for column in range(6):
        for r in range(3):
            s = 0.0
            for k in range(3):
                s += chain[3 * r + k] * pre.by_bias[k][column]
            by_i[r][9 + column] = -s
        for r in range(3, 9):
            by_i[r][9 + column] = -pre.by_bias[r][column]
    for k in range(9, 15):
        by_i[k][k], by_j[k][k] = -1.0, 1.0
    return error, by_i, by_j


# --- as a factor of a least-squares problem --------------------------------------


def inertial_value(nav: NavState, bias: ImuBias) -> Vector:
    """Rotation (row-major), position, velocity, gyroscope bias, accelerometer bias."""
    return [*nav.r, *nav.p, *nav.v, *bias.gyro, *bias.accel]


def to_inertial(x: Vector) -> tuple[NavState, ImuBias]:
    return (
        NavState(
            (x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8]),
            (x[9], x[10], x[11]), (x[12], x[13], x[14]),
        ),
        ImuBias((x[15], x[16], x[17]), (x[18], x[19], x[20])),
    )


def _retract(value: Vector, delta: Vector) -> Vector:
    nav, _ = to_inertial(value)
    turned = multiply(nav.r, so3_exp((delta[0], delta[1], delta[2])))
    return [*turned, *(value[9 + k] + delta[3 + k] for k in range(12))]


def inertial_variable(nav: NavState, bias: ImuBias, fixed: bool = False) -> Variable:
    return Variable(inertial_value(nav, bias), 15, _retract, fixed)


def imu_residual(i: int, j: int, pre: Preintegrated, gravity: Vec3) -> Residual:
    """Needs a random walk of both biases, without which the covariance is singular."""

    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        error, by_i, by_j = imu_factor(pre, *to_inertial(x[0]), *to_inertial(x[1]), gravity)
        return error, [by_i, by_j]

    return Residual((i, j), spd_inverse(pre.cov), evaluate)
