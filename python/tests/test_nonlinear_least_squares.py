"""foundations.nonlinear_least_squares - localization from bearings.

Pinned doubles are identical in cpp/tests/test_nonlinear_least_squares.cpp.
"""

import math

import pytest

from slam.core.least_squares import Options, Variable, build_system, factorize
from slam.foundations.nonlinear_least_squares import (
    bearing_cost,
    bearing_residual,
    localize_from_bearings,
)

LANDMARKS = [(3.0, 7.0), (9.0, 7.0), (3.0, 2.0), (9.0, 2.0)]
BEARINGS = [1.05, 0.302, -1.015, -0.312]
SIGMA = 0.03


def test_exact_bearings_give_back_the_position() -> None:
    truth = (4.0, 5.5)
    z = [math.atan2(y - truth[1], x - truth[0]) for x, y in LANDMARKS]
    result = localize_from_bearings(LANDMARKS, z, SIGMA, (6.0, 4.0))
    assert result.status == "converged"
    assert result.state[0] == pytest.approx(truth, abs=1e-9)
    assert bearing_cost(truth, LANDMARKS, z, SIGMA) == 0.0


def test_jacobian_matches_central_differences() -> None:
    residual = bearing_residual((3.0, 7.0), 1.05, SIGMA)
    h = 1e-6
    _, (jac,) = residual.evaluate([[1.2, 4.0]])
    for axis in range(2):
        ends = []
        for sign in (1.0, -1.0):
            p = [1.2, 4.0]
            p[axis] += sign * h
            ends.append(residual.evaluate([p])[0][0])
        assert jac[0][axis] == pytest.approx((ends[0] - ends[1]) / (2.0 * h), abs=1e-9)


def test_covariance_at_the_minimum_is_the_inverse_of_h() -> None:
    """Two perpendicular bearings at distance d: each fixes one axis with sigma * d."""
    landmarks, z = [(2.0, 0.0), (0.0, 2.0)], [0.0, math.pi / 2.0]
    result = localize_from_bearings(landmarks, z, 0.1, (0.3, -0.2))
    residuals = [bearing_residual(p, b, 0.1) for p, b in zip(landmarks, z, strict=True)]
    factor = factorize(build_system([Variable(result.state[0], 2)], residuals, result.state))
    assert factor is not None
    cov = factor.covariance(0, 0)
    assert cov[0][0] == pytest.approx(0.04) and cov[1][1] == pytest.approx(0.04)
    assert cov[0][1] == pytest.approx(0.0, abs=1e-9)


def test_gauss_newton_diverges_from_a_far_start_and_lm_converges() -> None:
    lost = localize_from_bearings(LANDMARKS, BEARINGS, SIGMA, (11.0, 1.0), Options(method="gn"))
    assert lost.status in ("singular", "diverged")
    assert math.hypot(*lost.state[0]) > 1e6
    costs = [it.cost for it in lost.history]
    assert any(b > a for a, b in zip(costs, costs[1:], strict=False))
    for x in range(1, 12, 2):
        for y in range(0, 10, 3):
            found = localize_from_bearings(LANDMARKS, BEARINGS, SIGMA, (float(x), float(y)))
            assert found.state[0] == pytest.approx([1.501, 4.445], abs=1e-3)


def test_start_on_a_landmark_uses_the_other_bearings() -> None:
    start = localize_from_bearings(LANDMARKS, BEARINGS, SIGMA, LANDMARKS[0])
    assert start.status == "converged"
    assert start.state[0] == pytest.approx([1.501, 4.445], abs=1e-3)


def test_landmarks_and_bearings_must_pair_up() -> None:
    with pytest.raises(ValueError):
        localize_from_bearings(LANDMARKS, [0.0], SIGMA, (0.0, 0.0))
    with pytest.raises(ValueError):
        bearing_cost((0.0, 0.0), LANDMARKS, [0.0], SIGMA)


def test_pinned_doubles_shared_with_cpp() -> None:
    result = localize_from_bearings(LANDMARKS, BEARINGS, SIGMA, (11.0, 1.0))
    assert result.state[0] == PIN_STATE
    assert [it.trial_cost for it in result.history][:4] == PIN_TRIALS


PIN_STATE = [1.5005527828801273, 4.4454454581004015]
PIN_TRIALS = [20703.716875214435, 1399.0615173807073, 24229.973793126206, 24229.329281984414]
