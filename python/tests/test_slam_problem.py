"""foundations.slam_problem - covariance of dead reckoning against closed forms and samples.

Pinned doubles are identical in cpp/tests/test_slam_problem.cpp.
"""

import math

import pytest

from slam.core.factors import between_residual, pose_information, pose_variable
from slam.core.geometry import pose_compose, pose_minus
from slam.core.least_squares import build_system, factorize
from slam.core.pose_gaussian import motion_jacobians
from slam.core.rng import Rng
from slam.core.types import Pose, Twist
from slam.foundations.slam_problem import dead_reckoning

START = Pose(1.0, 2.0, 0.4)
SQUARE = [Twist(1.0, 0.0, 0.0), Twist(1.0, 0.0, math.pi / 2.0)] * 4


def _det3(m: list[list[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def test_jacobians_match_central_differences() -> None:
    u = Twist(0.7, -0.2, 0.3)
    f, g = motion_jacobians(START, u)
    h = 1e-6
    for axis in range(3):
        d = [h if k == axis else 0.0 for k in range(3)]
        columns = []
        for sign in (1.0, -1.0):
            e = [sign * v for v in d]
            columns.append(
                (
                    pose_compose(Pose(START.x + e[0], START.y + e[1], START.theta + e[2]), u),
                    pose_compose(START, Twist(u.dx + e[0], u.dy + e[1], u.dtheta + e[2])),
                )
            )
        for jac, k in ((f, 0), (g, 1)):
            hi, lo = columns[0][k], columns[1][k]
            numeric = [(hi.x - lo.x), (hi.y - lo.y), (hi.theta - lo.theta)]
            for r in range(3):
                assert jac[r][axis] == pytest.approx(numeric[r] / (2.0 * h), abs=1e-8)


def test_straight_line_closed_form() -> None:
    """Along: n s^2. Across: n s^2 + d^2 q^2 (n-1) n (2n-1) / 6, so sigma grows as n^1.5."""
    n, d, s, q = 40, 0.5, 0.02, 0.01
    path = dead_reckoning(Pose(0.0, 0.0, 0.0), [Twist(d, 0.0, 0.0)] * n, s, q)
    assert len(path) == n + 1 and path[0].covariance == [[0.0] * 3] * 3
    cov = path[n].covariance
    assert cov[0][0] == pytest.approx(n * s * s)
    assert cov[1][1] == pytest.approx(n * s * s + (d * q) ** 2 * (n - 1) * n * (2 * n - 1) / 6.0)
    assert cov[2][2] == pytest.approx(n * q * q)
    assert cov[1][2] == pytest.approx(d * q * q * n * (n - 1) / 2.0)


def test_position_covariance_is_a_sum_over_lever_arms() -> None:
    """P_xy = n s^2 I + q^2 sum_k a_k a_k^T with a_k the lever arm from step k, turned by 90 deg."""
    s, q = 0.05, 0.03
    path = dead_reckoning(START, SQUARE, s, q)
    end = path[-1].pose
    arms = [(-(end.y - p.pose.y), end.x - p.pose.x) for p in path[1:]]
    for r in range(2):
        for c in range(2):
            expect = len(SQUARE) * s * s * (r == c) + q * q * sum(a[r] * a[c] for a in arms)
            assert path[-1].covariance[r][c] == pytest.approx(expect, abs=1e-12)


def test_position_uncertainty_can_shrink_but_the_determinant_cannot() -> None:
    out_and_back = [Twist(1.0, 0.0, 0.0)] * 10 + [Twist(-1.0, 0.0, 0.0)] * 10
    path = dead_reckoning(Pose(0.0, 0.0, 0.0), out_and_back, 0.001, 0.05)
    # Squared lever arms sum to 285 at the far end, 115 half way back, 670 at the start.
    lateral = [p.covariance[1][1] for p in path]
    for step, arms in ((10, 285.0), (15, 115.0), (20, 670.0)):
        assert lateral[step] == pytest.approx(step * 1e-6 + 0.0025 * arms)
    for a, b in zip(path, path[1:], strict=False):
        assert b.covariance[2][2] > a.covariance[2][2]
        assert _det3(b.covariance) >= _det3(a.covariance)


def test_pose_graph_without_loops_has_the_covariance_of_dead_reckoning() -> None:
    """The full posterior of a chain of odometry edges: the marginals of H^-1 are P."""
    s, q = 0.05, 0.035
    path = dead_reckoning(START, SQUARE, s, q)
    variables = [pose_variable(p.pose, fixed=k == 0) for k, p in enumerate(path)]
    information = pose_information(s, q)
    residuals = [between_residual(k, k + 1, u, information) for k, u in enumerate(SQUARE)]
    factor = factorize(build_system(variables, residuals, [v.value for v in variables]))
    assert factor is not None
    for k in range(1, len(path)):
        for got, expect in zip(factor.covariance(k, k), path[k].covariance, strict=True):
            assert got == pytest.approx(expect, abs=1e-12)


def test_first_order_covariance_matches_sampled_trajectories() -> None:
    s, q, runs = 0.02, 0.01, 4000
    predicted = dead_reckoning(START, SQUARE, s, q)[-1]
    rng = Rng(7)
    total = [[0.0] * 3 for _ in range(3)]
    for _ in range(runs):
        pose = START
        for u in SQUARE:
            noisy = Twist(
                u.dx + rng.gaussian(0.0, s),
                u.dy + rng.gaussian(0.0, s),
                u.dtheta + rng.gaussian(0.0, q),
            )
            pose = pose_compose(pose, noisy)
        turn = pose_minus(predicted.pose, pose).dtheta
        e = [pose.x - predicted.pose.x, pose.y - predicted.pose.y, turn]
        for r in range(3):
            for c in range(3):
                total[r][c] += e[r] * e[c] / runs
    for r in range(3):
        for c in range(3):
            scale = math.sqrt(predicted.covariance[r][r] * predicted.covariance[c][c])
            assert total[r][c] == pytest.approx(predicted.covariance[r][c], abs=0.07 * scale)


def test_pinned_doubles_shared_with_cpp() -> None:
    end = dead_reckoning(START, [Twist(0.5, 0.1, 0.3)] * 5, 0.05, 0.035)[-1]
    assert [end.pose.x, end.pose.y, end.pose.theta] == PIN_POSE
    assert [x for row in end.covariance for x in row] == PIN_COVARIANCE


PIN_POSE = [1.8484285164581122, 4.16556988075435, 1.9000000000000001]
PIN_COVARIANCE = [
    0.021048410791484708, -0.0010149484977382273, -0.005954944069450488,
    -0.0010149484977382273, 0.012761067179834176, 0.0004213506757640344,
    -0.005954944069450488, 0.0004213506757640344, 0.006125000000000001,
]  # fmt: skip
