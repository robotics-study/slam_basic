"""foundations.motion_models - densities that integrate to one, samples that follow them,
Jacobians against central differences, and recovery of the wheels from a square path.

Pinned doubles are identical in cpp/tests/test_motion_models.cpp.
"""

import math
from collections.abc import Callable

import pytest

from slam.core.geometry import pose_compose, pose_minus
from slam.core.rng import Rng
from slam.core.types import Pose, Twist
from slam.foundations.motion_models import (
    Turns,
    Velocity,
    Wheels,
    calibrate,
    decompose,
    odometry_covariance,
    odometry_density,
    sample_odometry,
    sample_velocity,
    square_path,
    turns_jacobian,
    turns_motion,
    velocity_covariance,
    velocity_density,
    velocity_jacobian,
    velocity_motion,
    wheel_motion,
)

START = Pose(1.0, 2.0, 0.4)
ARC = Velocity(1.0, 0.8, 1.5)
VELOCITY_NOISE = (0.02, 0.01, 0.03, 0.05, 0.01, 0.01)
STEP = Twist(1.2, 0.5, 0.7)
ODOMETRY_NOISE = (0.05, 0.01, 0.01, 0.02)


def _integral(density: Callable[[Pose], float], centre: Twist, spread: Twist, n: int) -> float:
    """Midpoint rule over a box of +-spread around the nominal end pose, robot frame."""
    total = 0.0
    for i in range(n):
        for j in range(n):
            for k in range(n):
                offset = [(2.0 * (q + 0.5) / n - 1.0) for q in (i, j, k)]
                m = Twist(
                    centre.dx + spread.dx * offset[0],
                    centre.dy + spread.dy * offset[1],
                    centre.dtheta + spread.dtheta * offset[2],
                )
                total += density(pose_compose(START, m))
    return total * 8.0 * spread.dx * spread.dy * spread.dtheta / n**3


def test_velocity_density_integrates_to_one() -> None:
    total = _integral(
        lambda p: velocity_density(p, START, ARC, VELOCITY_NOISE),
        velocity_motion(ARC), Twist(1.1, 1.3, 1.9), 44,
    )
    assert total == pytest.approx(1.0, abs=5e-3)


def test_odometry_density_integrates_to_one() -> None:
    total = _integral(
        lambda p: odometry_density(p, START, STEP, ODOMETRY_NOISE), STEP, Twist(1.0, 1.0, 1.4), 44
    )
    assert total == pytest.approx(1.0, abs=5e-3)


def test_samples_follow_the_densities() -> None:
    """E[1 / p] over samples inside a box is the volume of the box, whatever p is."""
    half = Twist(0.12, 0.12, 0.15)
    volume = 8.0 * half.dx * half.dy * half.dtheta
    runs = 40000
    for nominal, draw, density in (
        (
            velocity_motion(ARC),
            lambda rng: sample_velocity(START, ARC, VELOCITY_NOISE, rng),
            lambda p: velocity_density(p, START, ARC, VELOCITY_NOISE),
        ),
        (
            STEP,
            lambda rng: sample_odometry(START, STEP, ODOMETRY_NOISE, rng),
            lambda p: odometry_density(p, START, STEP, ODOMETRY_NOISE),
        ),
    ):
        rng = Rng(3)
        total = 0.0
        for _ in range(runs):
            p = draw(rng)
            m = pose_minus(START, p)
            if (
                abs(m.dx - nominal.dx) < half.dx
                and abs(m.dy - nominal.dy) < half.dy
                and abs(m.dtheta - nominal.dtheta) < half.dtheta
            ):
                total += 1.0 / density(p)
        assert total / runs == pytest.approx(volume, rel=0.06)


def _check_jacobian(
    jacobian: list[list[float]], motion: Callable[[list[float]], Twist], at: list[float]
) -> None:
    h = 1e-6
    for axis in range(3):
        hi = motion([v + (h if k == axis else 0.0) for k, v in enumerate(at)])
        lo = motion([v - (h if k == axis else 0.0) for k, v in enumerate(at)])
        numeric = [hi.dx - lo.dx, hi.dy - lo.dy, hi.dtheta - lo.dtheta]
        for r in range(3):
            assert jacobian[r][axis] == pytest.approx(numeric[r] / (2.0 * h), abs=1e-8)


@pytest.mark.parametrize("w", [0.0, 1e-4, 0.0014, -0.8, 2.5])
def test_velocity_jacobian_matches_central_differences(w: float) -> None:
    u = Velocity(1.3, w, 1.5)
    _check_jacobian(
        velocity_jacobian(u),
        lambda q: velocity_motion(Velocity(q[0], q[1], u.dt), q[2]),
        [u.v, u.w, 0.0],
    )


def test_odometry_jacobian_matches_central_differences() -> None:
    d = decompose(STEP)
    _check_jacobian(
        turns_jacobian(d), lambda q: turns_motion(Turns(q[0], q[1], q[2])),
        [d.rot1, d.trans, d.rot2],
    )


def test_velocity_motion_is_the_circular_arc() -> None:
    m = velocity_motion(ARC)
    turn, radius = ARC.w * ARC.dt, ARC.v / ARC.w
    assert m.dx == pytest.approx(radius * math.sin(turn), abs=1e-15)
    assert m.dy == pytest.approx(radius * (1.0 - math.cos(turn)), abs=1e-15)
    assert velocity_motion(Velocity(2.0, 0.0, 1.5)) == Twist(3.0, 0.0, 0.0)


def test_driving_in_reverse_is_not_a_half_turn() -> None:
    back = decompose(Twist(-1.0, 0.1, 0.2))
    assert back.trans < 0.0 and abs(back.rot1) < 0.11
    assert decompose(Twist(-1.0, -0.1, 0.2)).trans < 0.0
    assert decompose(Twist(0.0, 0.0, 0.7)) == Turns(0.0, 0.0, 0.7)
    for m in (Twist(-1.0, 0.1, 0.2), Twist(-1.0, -0.1, 0.2), STEP):
        again = turns_motion(decompose(m))
        assert (again.dx, again.dy, again.dtheta) == pytest.approx((m.dx, m.dy, m.dtheta))
    reverse = Velocity(-1.0, 0.8, 1.5)
    for w in (0.8, -0.8):
        end = pose_compose(START, velocity_motion(Velocity(-1.0, w, 1.5)))
        assert velocity_density(end, START, reverse, VELOCITY_NOISE) > 0.0
    peak = velocity_density(
        pose_compose(START, velocity_motion(reverse)), START, reverse, VELOCITY_NOISE
    )
    wrong = velocity_density(
        pose_compose(START, velocity_motion(ARC)), START, reverse, VELOCITY_NOISE
    )
    assert peak > 1.0 > 1e-6 > wrong


def test_density_is_unbounded_where_the_robot_did_not_move() -> None:
    assert velocity_density(START, START, ARC, VELOCITY_NOISE) == math.inf
    assert odometry_density(START, START, STEP, ODOMETRY_NOISE) == math.inf


@pytest.mark.parametrize("sigma", [0.05, 0.5])
def test_moments_of_a_noisy_turn_before_a_straight_drive(sigma: float) -> None:
    """Exact: E x = d e^(-s^2/2), Var x = d^2 (1 - e^(-s^2))^2 / 2,
    Var y = d^2 (1 - e^(-2 s^2)) / 2. To first order E x = d, Var x = 0, Var y = d^2 s^2."""
    d, runs = 2.0, 20000
    alpha = (0.0, sigma * sigma / (d * d), 0.0, 0.0)
    rng = Rng(11)
    xs, ys = [], []
    for _ in range(runs):
        p = sample_odometry(Pose(0.0, 0.0, 0.0), Twist(d, 0.0, 0.0), alpha, rng)
        xs.append(p.x)
        ys.append(p.y)
    s2 = sigma * sigma
    mean = sum(xs) / runs
    assert mean == pytest.approx(d * math.exp(-0.5 * s2), abs=0.01)
    var_x = sum((x - mean) ** 2 for x in xs) / runs
    var_y = sum(y * y for y in ys) / runs
    assert var_x == pytest.approx(0.5 * d * d * (1.0 - math.exp(-s2)) ** 2, rel=0.05)
    assert var_y == pytest.approx(0.5 * d * d * (1.0 - math.exp(-2.0 * s2)), rel=0.05)
    linear = odometry_covariance(Twist(d, 0.0, 0.0), alpha)
    assert linear[0][0] == 0.0 and linear[1][1] == pytest.approx(d * d * s2)


@pytest.mark.parametrize("scale", [1e-4])
def test_first_order_covariance_is_the_limit_of_small_noise(scale: float) -> None:
    velocity_noise = [a * scale for a in VELOCITY_NOISE]
    odometry_noise = [a * scale for a in ODOMETRY_NOISE]
    origin = Pose(0.0, 0.0, 0.0)
    runs = 20000
    for nominal, covariance, draw in (
        (velocity_motion(ARC), velocity_covariance(ARC, velocity_noise),
         lambda rng: sample_velocity(origin, ARC, velocity_noise, rng)),
        (STEP, odometry_covariance(STEP, odometry_noise),
         lambda rng: sample_odometry(origin, STEP, odometry_noise, rng)),
    ):
        rng = Rng(5)
        total = [[0.0] * 3 for _ in range(3)]
        for _ in range(runs):
            p = draw(rng)
            e = [p.x - nominal.dx, p.y - nominal.dy, p.theta - nominal.dtheta]
            for r in range(3):
                for c in range(3):
                    total[r][c] += e[r] * e[c] / runs
        for r in range(3):
            for c in range(3):
                unit = math.sqrt(covariance[r][r] * covariance[c][c])
                assert total[r][c] == pytest.approx(covariance[r][c], abs=0.03 * unit)


def test_without_the_extra_rotation_the_velocity_covariance_is_singular() -> None:
    p = velocity_covariance(ARC, (0.02, 0.01, 0.03, 0.05, 0.0, 0.0))
    det = (
        p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1])
        - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0])
        + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0])
    )
    assert abs(det) < 1e-15 * p[0][0] * p[1][1] * p[2][2] * 1e3


# --- wheels ---

NOMINAL = Wheels(1.0, 1.0, 0.4)


def test_wheel_motion_limits() -> None:
    assert wheel_motion(2.0, 2.0, 0.4) == Twist(2.0, 0.0, 0.0)
    spin = wheel_motion(-0.1, 0.1, 0.4)
    assert spin == Twist(0.0, 0.0, pytest.approx(0.5))


def test_correct_wheels_close_the_square() -> None:
    for clockwise in (True, False):
        end = square_path(NOMINAL, NOMINAL, 4.0, clockwise)[-1]
        assert (end.x, end.y) == pytest.approx((0.0, 0.0), abs=1e-14)


def _ends(actual: Wheels, believed: Wheels, side: float) -> list[tuple[float, float]]:
    out = []
    for clockwise in (True, False):
        end = square_path(actual, believed, side, clockwise)[-1]
        out.append((end.x, end.y))
    return out


def test_end_points_agree_with_the_first_order_formulas() -> None:
    side, eps = 4.0, 1e-5
    actual = Wheels(1.0 - 0.5 * eps, 1.0 + 0.5 * eps, 0.4 * (1.0 + 2.0 * eps))
    alpha = 0.5 * math.pi * 2.0 * eps
    beta = side * eps / actual.base
    cw, ccw = _ends(actual, NOMINAL, side)
    assert cw == pytest.approx((-2.0 * side * (alpha + beta),) * 2, rel=1e-3)
    assert ccw[0] == pytest.approx(-2.0 * side * (alpha - beta), rel=1e-3)
    assert ccw[1] == pytest.approx(2.0 * side * (alpha - beta), rel=1e-3)


def test_one_direction_can_hide_both_errors() -> None:
    """With alpha = beta the counterclockwise square closes and the clockwise one does not."""
    side, base = 4.0, 0.4
    beta = 0.02
    ratio = (1.0 + 0.5 * beta * base / side) / (1.0 - 0.5 * beta * base / side)
    left = 2.0 / (ratio + 1.0)
    actual = Wheels(left, ratio * left, base * 0.5 * math.pi / (0.5 * math.pi - beta))
    cw, ccw = _ends(actual, NOMINAL, side)
    assert math.hypot(*ccw) < 0.01
    assert math.hypot(*cw) == pytest.approx(4.0 * math.sqrt(2.0) * side * beta, rel=0.05)


def test_calibration_recovers_the_wheels() -> None:
    side = 4.0
    actual = Wheels(0.998, 1.002, 0.41)
    cw, ccw = _ends(actual, NOMINAL, side)
    before = max(math.hypot(*cw), math.hypot(*ccw))
    estimate = calibrate(NOMINAL, side, cw, ccw)
    after = max(math.hypot(*e) for e in _ends(actual, estimate, side))
    assert after < before / 10.0
    # The formulas are first order, so a second square removes what the first one left.
    again = calibrate(estimate, side, *_ends(actual, estimate, side))
    assert again.base == pytest.approx(actual.base, rel=1e-4)
    assert again.right / again.left == pytest.approx(actual.right / actual.left, rel=1e-5)
    assert max(math.hypot(*e) for e in _ends(actual, again, side)) < after / 10.0


def test_the_square_cannot_see_the_mean_diameter() -> None:
    large = Wheels(1.05, 1.05, 0.4 * 1.05)
    for end in _ends(large, NOMINAL, 4.0):
        assert end == pytest.approx((0.0, 0.0), abs=1e-13)


def test_pinned_doubles_shared_with_cpp() -> None:
    rng = Rng(7)
    a = sample_velocity(START, ARC, VELOCITY_NOISE, rng)
    b = sample_odometry(START, STEP, ODOMETRY_NOISE, rng)
    p = velocity_covariance(ARC, VELOCITY_NOISE)
    q = odometry_covariance(STEP, ODOMETRY_NOISE)
    w = calibrate(NOMINAL, 4.0, (-0.31, -0.28), (0.12, -0.14))
    assert [
        a.x, a.y, a.theta, b.x, b.y, b.theta,
        velocity_density(a, START, ARC, VELOCITY_NOISE),
        odometry_density(b, START, STEP, ODOMETRY_NOISE),
        p[0][0], p[0][1], p[1][2], q[0][0], q[0][1], q[1][2], w.left, w.right, w.base,
    ] == PINNED  # fmt: skip


PINNED = [
    2.3693728350674217, 3.045012849508489, 0.9044591186519223, 1.933081253342348,
    2.8046445073282897, 1.0833150251547634, 0.4598683830587282, 10.662807357616044,
    0.0732543730368756, -0.01167077346055009, 0.06986692681292672, 0.024816776788912337,
    -0.0070476648306096, 0.029631601691627485, 0.9986630980496547, 1.0013369019503453,
    0.4026434109275406,
]  # fmt: skip
