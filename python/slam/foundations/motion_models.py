"""Motion models: p(x' | x, u) from noisy velocities and from noisy odometry, and wheel calibration.

Both models perturb three numbers that describe one step and map them to a relative pose
(Thrun, Burgard & Fox, Probabilistic Robotics, ch. 5). A sample applies the map to a
perturbed triple. The density inverts the map, so it carries the determinant of the
Jacobian; without it the values are not a density over poses. The covariance uses the same
Jacobian to first order.

The wheel calibration is the bidirectional square path of Borenstein & Feng (T-RA 1996).
C++ mirror: foundations/motion_models.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.geometry import pose_compose, pose_minus, wrap
from ..core.least_squares import Matrix, zeros
from ..core.linalg import congruence
from ..core.rng import Rng
from ..core.types import Pose, Twist

# Half turn angle below which the derivative of sin(a)/a is taken from its series. The
# closed form subtracts two numbers near 1 there.
_SMALL_ANGLE = 1e-3
_HALF_PI = 0.5 * math.pi


def _normal(e: float, variance: float) -> float:
    return math.exp(-0.5 * e * e / variance) / math.sqrt(2.0 * math.pi * variance)


def _sinc(a: float) -> float:
    return math.sin(a) / a if a != 0.0 else 1.0


def _sinc_rate(a: float) -> float:
    if abs(a) < _SMALL_ANGLE:
        return a * (a * a / 30.0 - 1.0 / 3.0)
    return (math.cos(a) - math.sin(a) / a) / a


# --- velocity motion model ---


@dataclass(frozen=True)
class Velocity:
    """Constant velocities v (m/s) and w (rad/s) held for dt seconds."""

    v: float
    w: float
    dt: float


def velocity_variances(u: Velocity, alpha: Sequence[float]) -> tuple[float, float, float]:
    """Variances of v, of w and of the additional rotation rate g."""
    v2, w2 = u.v * u.v, u.w * u.w
    return (
        alpha[0] * v2 + alpha[1] * w2,
        alpha[2] * v2 + alpha[3] * w2,
        alpha[4] * v2 + alpha[5] * w2,
    )


def velocity_motion(u: Velocity, g: float = 0.0) -> Twist:
    """The arc in the robot frame. Written with its chord: length v dt sin(a)/a in the
    direction a = w dt / 2, which needs no special case for straight motion."""
    a = 0.5 * u.w * u.dt
    chord = u.v * u.dt * _sinc(a)
    return Twist(chord * math.cos(a), chord * math.sin(a), u.w * u.dt + g * u.dt)


def velocity_jacobian(u: Velocity) -> Matrix:
    """Derivative of velocity_motion with respect to (v, w, g), at g = 0."""
    a = 0.5 * u.w * u.dt
    c, s = math.cos(a), math.sin(a)
    k, rate = _sinc(a), _sinc_rate(a)
    half = 0.5 * u.v * u.dt * u.dt
    return [
        [u.dt * k * c, half * (rate * c - k * s), 0.0],
        [u.dt * k * s, half * (rate * s + k * c), 0.0],
        [0.0, u.dt, u.dt],
    ]


def velocity_covariance(u: Velocity, alpha: Sequence[float]) -> Matrix:
    """First-order covariance of the relative pose, in the robot frame."""
    return _mapped(velocity_jacobian(u), velocity_variances(u, alpha))


def sample_velocity(pose: Pose, u: Velocity, alpha: Sequence[float], rng: Rng) -> Pose:
    var_v, var_w, var_g = velocity_variances(u, alpha)
    v = u.v + rng.gaussian(0.0, math.sqrt(var_v))
    w = u.w + rng.gaussian(0.0, math.sqrt(var_w))
    g = rng.gaussian(0.0, math.sqrt(var_g))
    return pose_compose(pose, velocity_motion(Velocity(v, w, u.dt), g))


def velocity_density(after: Pose, pose: Pose, u: Velocity, alpha: Sequence[float]) -> float:
    """p(after | pose, u) for arcs of less than half a turn. The variances must be positive."""
    m = pose_minus(pose, after)
    distance = math.sqrt(m.dx * m.dx + m.dy * m.dy)
    if distance == 0.0:
        return math.inf
    a = math.atan2(m.dy, m.dx)
    # A chord that points backwards belongs to an arc driven in reverse.
    if a > _HALF_PI:
        a, distance = a - math.pi, -distance
    elif a <= -_HALF_PI:
        a, distance = a + math.pi, -distance
    k = _sinc(a)
    v = distance / (u.dt * k)
    w = 2.0 * a / u.dt
    g = wrap(m.dtheta - 2.0 * a) / u.dt
    var_v, var_w, var_g = velocity_variances(u, alpha)
    noise = _normal(v - u.v, var_v) * _normal(w - u.w, var_w) * _normal(g, var_g)
    return noise * 2.0 / (abs(distance) * k * u.dt * u.dt * u.dt)


# --- odometry motion model ---


@dataclass(frozen=True)
class Turns:
    """A relative pose as a turn, a straight drive and a second turn."""

    rot1: float
    trans: float
    rot2: float


def decompose(m: Twist) -> Turns:
    """The decomposition with the smaller first turn: a displacement that points backwards
    is a drive in reverse, not a half turn followed by a drive forwards."""
    trans = math.sqrt(m.dx * m.dx + m.dy * m.dy)
    rot1 = math.atan2(m.dy, m.dx) if trans > 0.0 else 0.0
    if rot1 > _HALF_PI:
        rot1, trans = rot1 - math.pi, -trans
    elif rot1 <= -_HALF_PI:
        rot1, trans = rot1 + math.pi, -trans
    return Turns(rot1, trans, wrap(m.dtheta - rot1))


def turns_motion(d: Turns) -> Twist:
    return Twist(d.trans * math.cos(d.rot1), d.trans * math.sin(d.rot1), d.rot1 + d.rot2)


def turns_variances(d: Turns, alpha: Sequence[float]) -> tuple[float, float, float]:
    r1, t, r2 = d.rot1 * d.rot1, d.trans * d.trans, d.rot2 * d.rot2
    return (
        alpha[0] * r1 + alpha[1] * t,
        alpha[2] * t + alpha[3] * (r1 + r2),
        alpha[0] * r2 + alpha[1] * t,
    )


def turns_jacobian(d: Turns) -> Matrix:
    """Derivative of turns_motion with respect to (rot1, trans, rot2)."""
    c, s = math.cos(d.rot1), math.sin(d.rot1)
    return [[-d.trans * s, c, 0.0], [d.trans * c, s, 0.0], [1.0, 0.0, 1.0]]


def odometry_covariance(m: Twist, alpha: Sequence[float]) -> Matrix:
    """First-order covariance of the relative pose, in the robot frame."""
    d = decompose(m)
    return _mapped(turns_jacobian(d), turns_variances(d, alpha))


def sample_odometry(pose: Pose, m: Twist, alpha: Sequence[float], rng: Rng) -> Pose:
    """`m` is the relative pose reported by the odometry."""
    d = decompose(m)
    var_1, var_t, var_2 = turns_variances(d, alpha)
    rot1 = d.rot1 + rng.gaussian(0.0, math.sqrt(var_1))
    trans = d.trans + rng.gaussian(0.0, math.sqrt(var_t))
    rot2 = d.rot2 + rng.gaussian(0.0, math.sqrt(var_2))
    return pose_compose(pose, turns_motion(Turns(rot1, trans, rot2)))


def odometry_density(after: Pose, pose: Pose, m: Twist, alpha: Sequence[float]) -> float:
    """p(after | pose, m). The variances must be positive."""
    d = decompose(m)
    e = decompose(pose_minus(pose, after))
    if e.trans == 0.0:
        return math.inf
    var_1, var_t, var_2 = turns_variances(d, alpha)
    total = 0.0
    # Driving forwards after a half turn reaches the same pose as driving in reverse.
    for turn, sign in ((0.0, 1.0), (math.pi, -1.0)):
        total += (
            _normal(wrap(e.rot1 + turn - d.rot1), var_1)
            * _normal(sign * e.trans - d.trans, var_t)
            * _normal(wrap(e.rot2 - turn - d.rot2), var_2)
        )
    return total / abs(e.trans)


def _mapped(jacobian: Matrix, variances: tuple[float, float, float]) -> Matrix:
    m = zeros(3, 3)
    for i in range(3):
        m[i][i] = variances[i]
    return congruence(jacobian, m)


# --- wheel odometry and its calibration ---


@dataclass(frozen=True)
class Wheels:
    """Diameters of the two wheels relative to the nominal one, and the wheelbase (m)."""

    left: float
    right: float
    base: float


def wheel_motion(left: float, right: float, base: float) -> Twist:
    """Relative pose after the wheels rolled `left` and `right` meters."""
    return velocity_motion(Velocity(0.5 * (left + right), (right - left) / base, 1.0))


def square_path(actual: Wheels, believed: Wheels, side: float, clockwise: bool) -> list[Pose]:
    """True poses of a robot that drives a square according to its own odometry: the start,
    then the pose after each straight side and each turn on the spot. The odometry computes
    with `believed`, the robot rolls on `actual`."""
    turn = (-_HALF_PI if clockwise else _HALF_PI) * 0.5 * believed.base
    slip_left = actual.left / believed.left
    slip_right = actual.right / believed.right
    poses = [Pose(0.0, 0.0, 0.0)]
    for left, right in ((side, side), (-turn, turn)) * 4:
        poses.append(
            pose_compose(
                poses[-1], wheel_motion(left * slip_left, right * slip_right, actual.base)
            )
        )
    return poses


def calibrate(
    believed: Wheels, side: float, cw: tuple[float, float], ccw: tuple[float, float]
) -> Wheels:
    """Wheels that explain where the robot stopped after a clockwise and a counterclockwise
    square, both measured from its start. The mean diameter is kept, because a square of
    the wrong size still closes."""
    # Rotation missing per turn, and rotation gained per side, averaged over both axes.
    alpha = -(cw[0] + ccw[0] + cw[1] - ccw[1]) / (8.0 * side)
    beta = -(cw[0] - ccw[0] + cw[1] + ccw[1]) / (8.0 * side)
    base = believed.base * _HALF_PI / (_HALF_PI - alpha)
    # A side of length s on an arc that turns by beta has radius s / beta.
    lean = 0.5 * beta * base / side
    ratio = (1.0 + lean) / (1.0 - lean) * believed.right / believed.left
    mean = 0.5 * (believed.left + believed.right)
    left = mean * 2.0 / (ratio + 1.0)
    return Wheels(left, ratio * left, base)
