"""core/pose_gaussian tests: the first-order Jacobians, and an update that equals the
information form and does not depend on the order of the measurements. The C++ mirror pins the
same doubles."""

import numpy as np
import pytest

from slam.core.geometry import pose_compose
from slam.core.pose_gaussian import (
    Innovation,
    PoseEstimate,
    correct,
    deviations,
    innovation,
    motion_jacobians,
    propagate,
)
from slam.core.types import Pose, Twist

PRIOR = PoseEstimate(
    Pose(1.0, 2.0, 0.4), [[0.04, 0.01, 0.002], [0.01, 0.09, -0.004], [0.002, -0.004, 0.01]]
)
LANDMARKS = [(4.0, 3.0), (0.5, 5.0), (2.0, -1.0)]
R = [0.05**2, 0.03**2]


def seen(estimate: PoseEstimate) -> list[Innovation]:
    readings = [(3.2, -0.05), (3.0, 1.3), (3.1, -1.7)]
    return [
        innovation(estimate.pose, m, *z) for m, z in zip(LANDMARKS, readings, strict=True)
    ]


def test_motion_jacobians_match_central_differences() -> None:
    u = Twist(0.7, -0.2, 0.5)
    f, g = motion_jacobians(PRIOR.pose, u)
    h = 1e-6

    def moved(dx: list[float], du: list[float]) -> np.ndarray:
        p, m = PRIOR.pose, u
        out = pose_compose(
            Pose(p.x + dx[0], p.y + dx[1], p.theta + dx[2]),
            Twist(m.dx + du[0], m.dy + du[1], m.dtheta + du[2]),
        )
        return np.array([out.x, out.y, out.theta])

    zero = [0.0, 0.0, 0.0]
    for k in range(3):
        step = [h if i == k else 0.0 for i in range(3)]
        back = [-v for v in step]
        assert np.array(f)[:, k] == pytest.approx((moved(step, zero) - moved(back, zero)) / (2 * h))
        assert np.array(g)[:, k] == pytest.approx((moved(zero, step) - moved(zero, back)) / (2 * h))


def test_the_innovation_jacobian_matches_central_differences() -> None:
    h = 1e-6
    p = PRIOR.pose
    one = innovation(p, LANDMARKS[0], 3.2, -0.05)
    for k in range(3):
        d = [h if i == k else 0.0 for i in range(3)]
        up = innovation(Pose(p.x + d[0], p.y + d[1], p.theta + d[2]), LANDMARKS[0], 3.2, -0.05)
        down = innovation(Pose(p.x - d[0], p.y - d[1], p.theta - d[2]), LANDMARKS[0], 3.2, -0.05)
        for row in range(2):
            # The innovation is z - h(x), so it falls when the prediction rises.
            assert one.h[row][k] == pytest.approx(-(up.y[row] - down.y[row]) / (2 * h), abs=1e-6)


def test_the_innovation_wraps_the_bearing() -> None:
    behind = innovation(Pose(0.0, 0.0, 0.0), (-2.0, -0.01), 2.0, 3.1)
    assert abs(behind.y[1]) < 0.1


def test_the_update_equals_the_information_form() -> None:
    """(P^-1 + H^T R^-1 H)^-1 is the posterior covariance."""
    after = correct(PRIOR, seen(PRIOR), R)
    information = np.linalg.inv(np.array(PRIOR.covariance))
    gradient = np.zeros(3)
    for one in seen(PRIOR):
        h = np.array(one.h)
        weight = np.diag([1.0 / R[0], 1.0 / R[1]])
        information += h.T @ weight @ h
        gradient += h.T @ weight @ np.array(one.y)
    expected = np.linalg.inv(information)
    assert np.array(after.covariance) == pytest.approx(expected, rel=1e-9)
    step = expected @ gradient
    moved = [after.pose.x - 1.0, after.pose.y - 2.0, after.pose.theta - 0.4]
    assert moved == pytest.approx(step.tolist(), rel=1e-9)


def test_the_order_of_the_measurements_does_not_matter() -> None:
    forward, backward = seen(PRIOR), seen(PRIOR)[::-1]
    a, b = correct(PRIOR, forward, R), correct(PRIOR, backward, R)
    assert np.array(a.covariance) == pytest.approx(np.array(b.covariance), rel=1e-12)
    assert (a.pose.x, a.pose.y, a.pose.theta) == pytest.approx((b.pose.x, b.pose.y, b.pose.theta))


def test_measurements_shrink_the_covariance_and_none_leave_it() -> None:
    assert correct(PRIOR, [], R) is PRIOR
    after = correct(PRIOR, seen(PRIOR)[:1], R)
    difference = np.array(PRIOR.covariance) - np.array(after.covariance)
    assert np.linalg.eigvalsh(difference).min() > -1e-15


def test_impossible_variances_are_rejected() -> None:
    with pytest.raises(ValueError, match="positive definite"):
        correct(PRIOR, seen(PRIOR)[:1], [-1.0, -1.0])


def test_deviations() -> None:
    sd, rho = deviations(PRIOR.covariance)
    assert sd == pytest.approx([0.2, 0.3, 0.1])
    assert rho == pytest.approx(0.01 / 0.06)
    assert deviations([[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])[1] == 0.0


def test_pinned_values() -> None:
    moved = propagate(PRIOR, Twist(0.7, -0.2, 0.5), [[0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.02]])
    after = correct(moved, seen(moved), R)
    assert (after.pose.x, after.pose.y) == (1.0251871387755198, 1.9543369960849768)
    assert after.pose.theta == 0.4281792619318069
    assert (after.covariance[0][0], after.covariance[0][2]) == (
        0.001524656197649642, 5.5200305963703477e-05,
    )  # fmt: skip
