"""Rigid motions in 3D: the only place that holds SO(3)/SE(3) formulas.

Mirrors the C++ `core/se3.hpp`. ``Pose3(r, t)`` is T_ab: it maps coordinates in frame b
to frame a, x_a = R x_b + t, with R stored row-major. Sums are evaluated left to right in
both languages, so results are bit-identical (spec/data_formats.md, "SE(3)").

Tangent vectors are (rho, phi) with the translational part first and describe
T = Exp(rho, phi) (Solà, Deray & Atchuthan, "A micro Lie theory for state estimation in
robotics", arXiv:1812.01537). The left Jacobian Jl of Exp satisfies
Exp(xi + d) = Exp(Jl(xi) d) Exp(xi) to first order, and the right one is Jr(xi) = Jl(-xi).
"""

from __future__ import annotations

import math

from .least_squares import Matrix, zeros
from .types import Pose, Pose3, Rotation, Vec3

IDENTITY: Rotation = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

# Below this squared angle the coefficients that divide a cancelled difference by a power
# of the angle use their Taylor series instead.
_SERIES_BELOW = 1e-2
# The two highest coefficients of the SE(3) Jacobian lose more digits, so their series is
# longer and is used up to an angle of 1 rad: 1/4!, 1/6!, ... and (k-1)/(2k+1)!, k = 2, 3, ...
_FOURTH = (1 / 24, 1 / 720, 1 / 40320, 1 / 3628800, 1 / 479001600, 1 / 87178291200,
           1 / 20922789888000)
_FIFTH = (1 / 120, 1 / 2520, 1 / 120960, 1 / 9979200, 1 / 1245404160, 1 / 217945728000,
          1 / 50812489728000)


def multiply(a: Rotation, b: Rotation) -> Rotation:
    """Matrix product a b."""

    def entry(i: int, j: int) -> float:
        return a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]

    return (
        entry(0, 0), entry(0, 1), entry(0, 2),
        entry(1, 0), entry(1, 1), entry(1, 2),
        entry(2, 0), entry(2, 1), entry(2, 2),
    )


def transpose(r: Rotation) -> Rotation:
    return (r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8])


def rotate(r: Rotation, v: Vec3) -> Vec3:
    return (
        r[0] * v[0] + r[1] * v[1] + r[2] * v[2],
        r[3] * v[0] + r[4] * v[1] + r[5] * v[2],
        r[6] * v[0] + r[7] * v[1] + r[8] * v[2],
    )


def compose(a: Pose3, b: Pose3) -> Pose3:
    """T_ac = T_ab T_bc."""
    return Pose3(multiply(a.r, b.r), act(a, b.t))


def inverse(a: Pose3) -> Pose3:
    r = transpose(a.r)
    t = rotate(r, a.t)
    return Pose3(r, (-t[0], -t[1], -t[2]))


def act(a: Pose3, p: Vec3) -> Vec3:
    """Coordinates of the point p of frame b in frame a."""
    q = rotate(a.r, p)
    return (q[0] + a.t[0], q[1] + a.t[1], q[2] + a.t[2])


def act_inverse(a: Pose3, p: Vec3) -> Vec3:
    """Coordinates of the point p of frame a in frame b, without forming the inverse."""
    return rotate(transpose(a.r), (p[0] - a.t[0], p[1] - a.t[1], p[2] - a.t[2]))


def from_rpy(roll: float, pitch: float, yaw: float) -> Rotation:
    """R_z(yaw) R_y(pitch) R_x(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
        -sp, cp * sr, cp * cr,
    )


def body_rate(roll: float, pitch: float, rates: Vec3) -> Vec3:
    """Angular velocity in body axes of from_rpy(roll, pitch, yaw) while the three angles
    change at `rates` (roll, pitch, yaw). It does not depend on yaw itself."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    d_roll, d_pitch, d_yaw = rates
    return (
        d_roll - d_yaw * sp,
        d_pitch * cr + d_yaw * cp * sr,
        -d_pitch * sr + d_yaw * cp * cr,
    )


def from_degrees(values: tuple[float, ...]) -> Pose3:
    """The yaml form [x, y, z, roll, pitch, yaw] with angles in degrees."""
    x, y, z, roll, pitch, yaw = values
    return Pose3(from_rpy(math.radians(roll), math.radians(pitch), math.radians(yaw)), (x, y, z))


def lift(p: Pose) -> Pose3:
    """The planar pose p as a motion in 3D (z = 0, rotation about z)."""
    c = math.cos(p.theta)
    s = math.sin(p.theta)
    return Pose3((c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0), (p.x, p.y, 0.0))


def planar_pose(a: Pose3) -> Pose:
    """The pose seen from above: (x, y, yaw), with the yaw of `from_rpy`."""
    return Pose(a.t[0], a.t[1], math.atan2(a.r[3], a.r[0]))


def to_quaternion(r: Rotation) -> tuple[float, float, float, float]:
    """Unit quaternion (x, y, z, w) with w >= 0. Divides by its largest component."""
    trace = r[0] + r[4] + r[8]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = ((r[7] - r[5]) / s, (r[2] - r[6]) / s, (r[3] - r[1]) / s, 0.25 * s)
    elif r[0] >= r[4] and r[0] >= r[8]:
        s = 2.0 * math.sqrt(1.0 + r[0] - r[4] - r[8])
        q = (0.25 * s, (r[1] + r[3]) / s, (r[2] + r[6]) / s, (r[7] - r[5]) / s)
    elif r[4] >= r[8]:
        s = 2.0 * math.sqrt(1.0 + r[4] - r[0] - r[8])
        q = ((r[1] + r[3]) / s, 0.25 * s, (r[5] + r[7]) / s, (r[2] - r[6]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + r[8] - r[0] - r[4])
        q = ((r[2] + r[6]) / s, (r[5] + r[7]) / s, 0.25 * s, (r[3] - r[1]) / s)
    return q if q[3] >= 0.0 else (-q[0], -q[1], -q[2], -q[3])


def from_quaternion(q: tuple[float, float, float, float]) -> Rotation:
    x, y, z, w = q
    return (
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y),
    )


def _sinc(x: float) -> float:
    return 1.0 if x == 0.0 else math.sin(x) / x


def _polynomial(phi: Vec3, first: float, second: float) -> Rotation:
    """I + first [phi]_x + second [phi]_x^2, the form shared by Exp and both Jacobians."""
    x, y, z = phi
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = second * (x * y), second * (x * z), second * (y * z)
    return (
        1.0 - second * (yy + zz), xy - first * z, xz + first * y,
        xy + first * z, 1.0 - second * (xx + zz), yz - first * x,
        xz - first * y, yz + first * x, 1.0 - second * (xx + yy),
    )


def _norm_sq(v: Vec3) -> float:
    return v[0] * v[0] + v[1] * v[1] + v[2] * v[2]


def so3_exp(phi: Vec3) -> Rotation:
    """Rodrigues' formula; (1 - cos)/theta^2 in half-angle form avoids cancellation."""
    theta = math.sqrt(_norm_sq(phi))
    half = _sinc(0.5 * theta)
    return _polynomial(phi, _sinc(theta), 0.5 * (half * half))


def so3_log(r: Rotation) -> Vec3:
    """Rotation vector with angle in [0, pi]. Through the quaternion, so it stays accurate
    near 0 and near pi, where the trace formula does not."""
    x, y, z, w = to_quaternion(r)
    n = math.sqrt(_norm_sq((x, y, z)))
    k = 2.0 if n == 0.0 else 2.0 * math.atan2(n, w) / n
    return (k * x, k * y, k * z)


def skew(v: Vec3) -> Rotation:
    """[v]_x, the matrix with [v]_x w = v x w."""
    return (0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0)


def _third(sq: float, theta: float) -> float:
    """(theta - sin theta) / theta^3."""
    if sq < _SERIES_BELOW:
        return 1.0 / 6.0 - sq * (1.0 / 120.0 - sq * (1.0 / 5040.0 - sq / 362880.0))
    return (theta - math.sin(theta)) / (sq * theta)


def so3_left_jacobian(phi: Vec3) -> Rotation:
    """I + (1 - cos)/theta^2 [phi]_x + (theta - sin)/theta^3 [phi]_x^2. The average of the
    rotations Exp(s phi) over 0 <= s <= 1."""
    sq = _norm_sq(phi)
    theta = math.sqrt(sq)
    half = _sinc(0.5 * theta)
    return _polynomial(phi, 0.5 * (half * half), _third(sq, theta))


def so3_left_jacobian_inverse(phi: Vec3) -> Rotation:
    """Exists for angles below 2 pi."""
    sq = _norm_sq(phi)
    if sq < _SERIES_BELOW:
        d = 1.0 / 12.0 + sq * (1.0 / 720.0 + sq * (1.0 / 30240.0 + sq / 1209600.0))
    else:
        half = 0.5 * math.sqrt(sq)
        d = (1.0 - half * math.cos(half) / math.sin(half)) / sq
    return _polynomial(phi, -0.5, d)


def se3_exp(rho: Vec3, phi: Vec3) -> Pose3:
    """R = Exp(phi), t = V(phi) rho with V the left Jacobian of SO(3)."""
    return Pose3(so3_exp(phi), rotate(so3_left_jacobian(phi), rho))


def se3_log(a: Pose3) -> tuple[Vec3, Vec3]:
    """(rho, phi) with se3_exp(rho, phi) = a."""
    phi = so3_log(a.r)
    return rotate(so3_left_jacobian_inverse(phi), a.t), phi


def interpolate(a: Pose3, b: Pose3, s: float) -> Pose3:
    """a Exp(s Log(a^-1 b)): constant body velocity from a (s = 0) to b (s = 1)."""
    rho, phi = se3_log(compose(inverse(a), b))
    return compose(
        a, se3_exp((s * rho[0], s * rho[1], s * rho[2]), (s * phi[0], s * phi[1], s * phi[2]))
    )


def _blocks(diagonal: Rotation, corner: Rotation) -> Matrix:
    """[[D, C], [0, D]], the form of every 6x6 matrix acting on (rho, phi)."""
    out = zeros(6, 6)
    for r in range(3):
        for c in range(3):
            out[r][c] = out[r + 3][c + 3] = diagonal[3 * r + c]
            out[r][c + 3] = corner[3 * r + c]
    return out


def adjoint(a: Pose3) -> Matrix:
    """The matrix Ad with a Exp(xi) a^-1 = Exp(Ad xi)."""
    return _blocks(a.r, multiply(skew(a.t), a.r))


def _alternating(sq: float, coefficients: tuple[float, ...]) -> float:
    """c0 - c1 sq + c2 sq^2 - ..."""
    total = 0.0
    for c in reversed(coefficients):
        total = c - sq * total
    return total


def _coupling(rho: Vec3, phi: Vec3) -> Rotation:
    """The upper right block of the SE(3) left Jacobian (Barfoot, State Estimation for
    Robotics; eq. 180 of Solà et al.)."""
    sq = _norm_sq(phi)
    theta = math.sqrt(sq)
    c3 = _third(sq, theta)
    if sq < 1.0:
        c4, c5 = _alternating(sq, _FOURTH), _alternating(sq, _FIFTH)
    else:
        cosine = math.cos(theta)
        c4 = (sq + 2.0 * cosine - 2.0) / (2.0 * sq * sq)
        c5 = (2.0 * theta - 3.0 * math.sin(theta) + theta * cosine) / (2.0 * sq * sq * theta)
    p, f = skew(rho), skew(phi)
    fp, pf = multiply(f, p), multiply(p, f)
    fpf = multiply(fp, f)
    ffp, pff = multiply(f, fp), multiply(pf, f)
    fpff, ffpf = multiply(fpf, f), multiply(f, fpf)

    def entry(k: int) -> float:
        return (
            0.5 * p[k]
            + c3 * (fp[k] + pf[k] + fpf[k])
            + c4 * (ffp[k] + pff[k] - 3.0 * fpf[k])
            + c5 * (fpff[k] + ffpf[k])
        )

    return (
        entry(0), entry(1), entry(2), entry(3), entry(4), entry(5), entry(6), entry(7), entry(8),
    )


def se3_left_jacobian(rho: Vec3, phi: Vec3) -> Matrix:
    return _blocks(so3_left_jacobian(phi), _coupling(rho, phi))


def se3_left_jacobian_inverse(rho: Vec3, phi: Vec3) -> Matrix:
    inv = so3_left_jacobian_inverse(phi)
    corner = multiply(multiply(inv, _coupling(rho, phi)), inv)
    return _blocks(
        inv,
        (
            -corner[0], -corner[1], -corner[2],
            -corner[3], -corner[4], -corner[5],
            -corner[6], -corner[7], -corner[8],
        ),
    )
