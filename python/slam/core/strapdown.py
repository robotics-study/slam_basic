"""Strapdown integration of IMU samples and the linearized error of every step.

Mirrors the C++ `core/strapdown.hpp`. The state is the orientation R of the body in the
world, the position p and the velocity v, both in world axes. An interval between two
samples uses the mean of the two readings, minus the biases, and rotates the specific
force with the orientation in the middle of the interval, which makes the method second
order in the sampling interval.

The error of a state is (dtheta, dp, dv) with R_true = R Exp(dtheta), p_true = p + dp and
v_true = v + dv (Solà, arXiv:1711.02508, local angular error). `Transition` holds the exact
derivative of one step with respect to that error, to the biases and to gravity. Filters
and preintegration both use it: preintegration is the same integration started at the
identity without gravity.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .least_squares import Matrix, zeros
from .linalg import transposed
from .se3 import IDENTITY, from_rpy, multiply, rotate, skew, so3_exp, so3_left_jacobian
from .types import ImuSample, Rotation, Vec3

ZERO: Vec3 = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class NavState:
    """Orientation, position and velocity of the body."""

    r: Rotation = IDENTITY
    p: Vec3 = ZERO
    v: Vec3 = ZERO


@dataclass(frozen=True)
class ImuBias:
    gyro: Vec3 = ZERO
    accel: Vec3 = ZERO


@dataclass(frozen=True)
class ImuNoise:
    """Densities of the white noise and of the random walk of the biases, in the units of
    the scenario's imu block."""

    gyro: float
    accel: float
    gyro_walk: float = 0.0
    accel_walk: float = 0.0


@dataclass(frozen=True)
class Transition:
    """One integration step of length dt. The error after it is, to first order,

        dtheta' = turn dtheta + turn_bias dbg
        dv'     = dv + force_turn dtheta + force_gyro dbg + force_accel dba + dt dg
        dp'     = dp + dt dv + dt/2 (dv' - dv)
    """

    dt: float
    turn: Rotation
    turn_bias: Rotation
    force_turn: Rotation
    force_gyro: Rotation
    force_accel: Rotation


def scaled(k: float, m: Rotation) -> Rotation:
    return (
        k * m[0], k * m[1], k * m[2], k * m[3], k * m[4], k * m[5], k * m[6], k * m[7], k * m[8],
    )


def unbiased_mean(a: ImuSample, b: ImuSample, bias: ImuBias) -> tuple[Vec3, Vec3]:
    """Angular rate and specific force between two successive samples."""

    def mean(x: Vec3, y: Vec3, offset: Vec3) -> Vec3:
        return (
            0.5 * (x[0] + y[0]) - offset[0],
            0.5 * (x[1] + y[1]) - offset[1],
            0.5 * (x[2] + y[2]) - offset[2],
        )

    return mean(a.gyro, b.gyro, bias.gyro), mean(a.accel, b.accel, bias.accel)


def advance(state: NavState, rate: Vec3, force: Vec3, gravity: Vec3, dt: float) -> NavState:
    """The state after dt seconds of constant angular rate and specific force."""
    half = 0.5 * dt
    middle = multiply(state.r, so3_exp((half * rate[0], half * rate[1], half * rate[2])))
    f = rotate(middle, force)
    a = (f[0] + gravity[0], f[1] + gravity[1], f[2] + gravity[2])
    p, v = state.p, state.v
    return NavState(
        multiply(state.r, so3_exp((dt * rate[0], dt * rate[1], dt * rate[2]))),
        (
            p[0] + dt * v[0] + half * dt * a[0],
            p[1] + dt * v[1] + half * dt * a[1],
            p[2] + dt * v[2] + half * dt * a[2],
        ),
        (v[0] + dt * a[0], v[1] + dt * a[1], v[2] + dt * a[2]),
    )


def linearize(r: Rotation, rate: Vec3, force: Vec3, dt: float) -> Transition:
    """The derivative of `advance` at a state with orientation r. Raising the gyroscope
    bias turns the middle of the interval back, hence the term force_gyro."""
    half = 0.5 * dt
    to_middle = (half * rate[0], half * rate[1], half * rate[2])
    turn = (-dt * rate[0], -dt * rate[1], -dt * rate[2])
    # Jr(x) = Jl(-x)
    right_half = so3_left_jacobian((-to_middle[0], -to_middle[1], -to_middle[2]))
    in_start = so3_exp(to_middle)
    middle = multiply(r, in_start)
    return Transition(
        dt,
        so3_exp(turn),
        scaled(-dt, so3_left_jacobian(turn)),
        scaled(-dt, multiply(r, skew(rotate(in_start, force)))),
        scaled(half * dt, multiply(multiply(middle, skew(force)), right_half)),
        scaled(-dt, middle),
    )


def apply_transition(step: Transition, m: Matrix) -> Matrix:
    """F m for the transition F of the error (dtheta, dp, dv, dbg, dba) or (..., dg), whose
    dimension, 15 or 18, is the number of rows of m. The rows of the biases and of gravity
    do not change, and the zero blocks of F are skipped."""
    n, columns = len(m), len(m[0])
    out = zeros(9, columns)
    dt, half = step.dt, 0.5 * step.dt
    turn, turn_bias = step.turn, step.turn_bias
    by_angle, by_gyro, by_accel = step.force_turn, step.force_gyro, step.force_accel
    for i in range(3):
        a, b, c = 3 * i, 3 * i + 1, 3 * i + 2
        for k in range(columns):
            x0, x1, x2 = m[0][k], m[1][k], m[2][k]
            g0, g1, g2 = m[9][k], m[10][k], m[11][k]
            dv = (
                by_angle[a] * x0 + by_angle[b] * x1 + by_angle[c] * x2
                + by_gyro[a] * g0 + by_gyro[b] * g1 + by_gyro[c] * g2
                + by_accel[a] * m[12][k] + by_accel[b] * m[13][k] + by_accel[c] * m[14][k]
            )
            if n == 18:
                dv += dt * m[15 + i][k]
            out[i][k] = (
                turn[a] * x0 + turn[b] * x1 + turn[c] * x2
                + turn_bias[a] * g0 + turn_bias[b] * g1 + turn_bias[c] * g2
            )
            out[3 + i][k] = m[3 + i][k] + dt * m[6 + i][k] + half * dv
            out[6 + i][k] = m[6 + i][k] + dv
    out.extend(row[:] for row in m[9:])
    return out


def propagate_covariance(step: Transition, p: Matrix, noise: ImuNoise) -> Matrix:
    """F P F^T + Q. The noise of the angular rate is isotropic, and so is that of the
    specific force, hence no rotation appears in Q; terms of higher order in dt that couple
    the gyroscope noise with the velocity are left out."""
    n = len(p)
    half = apply_transition(step, p)  # F P
    full = apply_transition(step, transposed(half))  # F (F P)^T
    dt = step.dt
    accel = noise.accel * noise.accel * dt
    q = (noise.gyro * noise.gyro * dt, 0.25 * dt * dt * accel, accel,
         noise.gyro_walk * noise.gyro_walk * dt, noise.accel_walk * noise.accel_walk * dt)
    for block, variance in enumerate(q):
        for i in range(3 * block, 3 * block + 3):
            full[i][i] += variance
    for i in range(3):
        full[3 + i][6 + i] += 0.5 * dt * accel
    for r in range(n):
        for c in range(r):
            full[r][c] = full[c][r]
    return full


@dataclass(frozen=True)
class Alignment:
    """What samples taken at rest determine: roll and pitch, and the biases except the part
    of the accelerometer bias that is perpendicular to gravity."""

    r: Rotation
    bias: ImuBias


def align_at_rest(samples: Sequence[ImuSample], gravity: float, yaw: float = 0.0) -> Alignment:
    """The mean angular rate at rest is the gyroscope bias. The mean specific force is the
    reaction to gravity plus the accelerometer bias; its direction gives roll and pitch, and
    its excess length is the only part of the bias that shows. The heading is an input."""
    n = float(len(samples))
    gyro, force = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    for s in samples:
        for i in range(3):
            gyro[i] += s.gyro[i]
            force[i] += s.accel[i]
    x, y, z = force[0] / n, force[1] / n, force[2] / n
    norm = math.sqrt(x * x + y * y + z * z)
    excess = (norm - gravity) / norm
    return Alignment(
        from_rpy(math.atan2(y, z), math.atan2(-x, math.sqrt(y * y + z * z)), yaw),
        ImuBias(
            (gyro[0] / n, gyro[1] / n, gyro[2] / n), (excess * x, excess * y, excess * z)
        ),
    )
