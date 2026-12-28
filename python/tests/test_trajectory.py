"""The spline trajectory: closed-form derivatives, continuity, rest, and step times."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.trajectory import Spline
from slam.core.types import SplineConfig, Vec3, Vec6

CONTROL: tuple[Vec6, ...] = (
    (0.0, 0.0, 0.3, 0.0, 0.0, 0.0),
    (1.0, 0.2, 0.5, 20.0, -30.0, 80.0),
    (1.5, 1.4, 0.2, -40.0, 85.0, 200.0),  # pitch passes near 90 degrees
    (0.4, 2.0, 0.4, 10.0, 95.0, 330.0),
    (-0.5, 1.0, 0.6, 30.0, 20.0, 400.0),
    (0.0, 0.0, 0.3, 0.0, 0.0, 520.0),
)
SPLINE = Spline(SplineConfig(tick=0.1, knot=0.4, control=CONTROL))


def _difference(a: Vec3, b: Vec3, dt: float) -> np.ndarray:
    return (np.array(b) - np.array(a)) / dt


@pytest.mark.parametrize("time", [0.05, 0.31, 0.4, 0.77, 1.1])
def test_derivatives_match_finite_differences(time: float) -> None:
    h = 1e-5
    before, now, after = (SPLINE.state(time + d) for d in (-h, 0.0, h))
    velocity = _difference(before.pose.t, after.pose.t, 2 * h)
    assert now.velocity == pytest.approx(velocity, abs=1e-7)
    acceleration = _difference(before.velocity, after.velocity, 2 * h)
    assert now.acceleration == pytest.approx(acceleration, abs=1e-3)
    # The body rate is the derivative of Log(R(t)^T R(t + h)), which the angles never enter.
    turn = se3.so3_log(se3.multiply(se3.transpose(before.pose.r), after.pose.r))
    assert now.angular_rate == pytest.approx([x / (2 * h) for x in turn], abs=1e-6)


def test_value_and_two_derivatives_are_continuous_at_the_knots() -> None:
    for knot in (0.4, 0.8):
        left, right = SPLINE.state(knot - 1e-12), SPLINE.state(knot)
        assert left.pose.t == pytest.approx(right.pose.t, abs=1e-10)
        assert left.velocity == pytest.approx(right.velocity, abs=1e-10)
        assert left.acceleration == pytest.approx(right.acceleration, abs=1e-9)
        assert left.angular_rate == pytest.approx(right.angular_rate, abs=1e-9)


def test_hand_values_at_a_knot() -> None:
    # At u = 0 the weights are 1/6, 4/6, 1/6; velocity (c2 - c0)/2h; acceleration
    # (c0 - 2 c1 + c2)/h^2.
    state = SPLINE.state(0.0)
    assert state.pose.t == pytest.approx(((4.0 + 1.5) / 6, (0.8 + 1.4) / 6, 2.5 / 6), abs=1e-15)
    assert state.velocity == pytest.approx((1.5 / 0.8, 1.4 / 0.8, -0.1 / 0.8), abs=1e-14)
    assert state.acceleration == pytest.approx((-0.5 / 0.16, 1.0 / 0.16, -0.5 / 0.16), abs=1e-13)


def test_equal_control_points_hold_exactly_still() -> None:
    point = (1.1, -2.3, 0.7, 3.0, -5.0, 77.0)
    spline = Spline(SplineConfig(0.1, 0.3, (point,) * 5 + ((2.0, 0.0, 0.0, 0.0, 0.0, 0.0),)))
    for time in (0.0, 0.123, 0.3, 0.45):
        state = spline.state(time)
        assert state.pose == se3.from_degrees(point)
        assert state.velocity == state.acceleration == state.angular_rate == (0.0, 0.0, 0.0)


def test_steps_cover_the_whole_duration() -> None:
    assert SPLINE.duration == pytest.approx(1.2)
    assert SPLINE.steps == 13  # 1.2 / 0.1 falls just below 12 in floating point
    assert SPLINE.stamp(3) == 3 * 0.1
    # The last instant belongs to the last segment, whose end weights mirror its start.
    end = SPLINE.pose(SPLINE.duration)
    expected = [(a + 4 * b + c) / 6 for a, b, c in zip(*CONTROL[3:], strict=True)][:3]
    assert end.t == pytest.approx(expected, abs=1e-14)
    assert Spline(SplineConfig(0.5, 0.4, CONTROL)).steps == 3  # 0, 0.5, 1.0


def test_planar_pose_wraps_the_yaw() -> None:
    pose = SPLINE.planar_pose(1.0)
    r = SPLINE.pose(1.0).r
    assert -math.pi <= pose.theta < math.pi
    assert pose.theta == pytest.approx(math.atan2(r[3], r[0]), abs=1e-12)
