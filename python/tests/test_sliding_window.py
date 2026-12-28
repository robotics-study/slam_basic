"""sliding_window tests: the prior against the Schur complement, and what fixing or moving
its linearization points does to the information about the heading."""

from __future__ import annotations

import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.factors import (
    bearing_range_residual,
    between_residual,
    diagonal,
    point_variable,
    pose_information,
    pose_variable,
    prior_residual,
)
from slam.core.geometry import wrap
from slam.core.least_squares import Residual, Vector, build_system
from slam.core.rng import Rng
from slam.core.sim import build_episode
from slam.core.types import Pose, Step, Twist
from slam.graph_based.sliding_window import (
    Frame,
    Settings,
    SlidingWindow,
    Strategy,
    difference,
    held,
    marginalize,
    prior_as_residual,
)
from slam.maps.loader import load_scenario

MOTION = pose_information(0.05, 0.035)
SENSOR = diagonal(1.0 / 0.05**2, 1.0 / 0.03**2)


def _episode(seed: int) -> list[Step]:
    sc = load_scenario(SCENARIO_DIR / "loop01_ring.yaml")
    return build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks, sc.sigma_xy,
        sc.sigma_theta, seed,
    ).steps  # fmt: skip


def _run(
    steps: list[Step], window: int, strategy: Strategy, sigma_start: float = 0.01,
    offset: float = 0.0,
) -> list[Frame]:  # fmt: skip
    gt = steps[0].gt
    start = Pose(gt.x, gt.y, wrap(gt.theta + offset))
    prior = diagonal(1e4, 1e4, 1.0 / sigma_start**2)
    smoother = SlidingWindow(Settings(window, strategy, start, prior, MOTION, SENSOR))
    return [smoother.update(step) for step in steps]


def _problem() -> tuple[list[Residual], list[Vector]]:
    """Two poses and two landmarks, not at the minimum. Variable 0 is the pose to remove."""
    state = [[0.1, 0.0, 0.05], [1.0, 0.1, 0.2], [2.0, 1.5], [1.0, -2.0]]
    residuals = [
        prior_residual(0, Pose(0.0, 0.0, 0.0), diagonal(4.0, 4.0, 9.0)),
        between_residual(0, 1, Twist(1.0, 0.0, 0.1), [[9, 1, 0], [1, 9, 0], [0, 0, 16.0]]),
        bearing_range_residual(0, 2, 2.4, 0.6, SENSOR),
        bearing_range_residual(0, 3, 2.3, -1.2, SENSOR),
    ]
    return residuals, state


def test_the_prior_is_the_schur_complement_of_the_normal_equations() -> None:
    residuals, state = _problem()
    prior = marginalize(residuals, state, 0)
    variables = [pose_variable(Pose(*x)) for x in state[:2]]
    variables += [point_variable(*x) for x in state[2:]]
    h, b = (np.array(m) for m in build_system(variables, residuals, state).dense())
    schur = h[3:, 3:] - h[3:, :3] @ np.linalg.solve(h[:3, :3], h[:3, 3:])
    rhs = b[3:] - h[3:, :3] @ np.linalg.solve(h[:3, :3], b[:3])
    a, e = np.array(prior.a), np.array(prior.e)
    assert prior.keys == (1, 2, 3)
    assert a.T @ a == pytest.approx(schur, abs=1e-9)
    assert a.T @ e == pytest.approx(rhs, abs=1e-9)


def test_the_prior_residual_is_linear_in_the_increment() -> None:
    residuals, state = _problem()
    prior = marginalize(residuals, state, 0)
    residual = prior_as_residual(prior)
    at_reference, jacobians = residual.evaluate(state[1:])
    assert at_reference == pytest.approx(prior.e)
    moved = [[1.3, 0.0, 0.2 + 2 * math.pi + 0.1], [2.1, 1.4], [0.8, -2.2]]
    e, again = residual.evaluate(moved)
    delta = np.array([0.3, -0.1, 0.1, 0.1, -0.1, -0.2, -0.2])
    assert e == pytest.approx(np.array(prior.e) + np.array(prior.a) @ delta)
    assert again == jacobians


def test_difference_wraps_the_heading_only() -> None:
    assert difference([1.0, 2.0, 3.1], [0.0, 0.0, -3.1]) == pytest.approx([1, 2, 6.2 - 2 * math.pi])
    assert difference([7.0, 1.0], [0.0, 0.0]) == [7.0, 1.0]


def test_a_moved_linearization_point_adds_information_about_a_rotation() -> None:
    """Worked example of the page: a landmark at (4, 0) in the prior and (4, 0.2) now."""
    seen = bearing_range_residual(0, 1, 4.0, 0.0, SENSOR)
    pose, first, now = [0.0, 0.0, 0.0], [4.0, 0.0], [4.0, 0.2]
    rotation = np.array([0.0, 0.0, 1.0, -now[1], now[0]])

    def information(residual: Residual) -> float:
        _, (j_pose, j_landmark) = residual.evaluate([pose, now])
        j = np.hstack([j_pose, j_landmark])
        return float(rotation @ j.T @ np.array(SENSOR) @ j @ rotation)

    assert information(seen) == pytest.approx(0.0, abs=1e-9)
    assert information(held(seen, [None, first])) == pytest.approx(16.0)


def test_only_fixed_linearization_points_keep_the_heading_unknown() -> None:
    steps = _episode(0)[:12]
    unknown = 100.0
    for frame in _run(steps, 5, "first_estimates", unknown):
        assert math.sqrt(frame.covariance[2][2]) == pytest.approx(unknown, rel=1e-3)
    claimed = [math.sqrt(f.covariance[2][2]) for f in _run(steps, 5, "marginalized", unknown)]
    assert claimed[4] == pytest.approx(unknown, rel=1e-3)  # nothing marginalized yet
    assert claimed[-1] < 0.1


def test_a_window_as_long_as_the_run_makes_all_strategies_equal() -> None:
    steps = _episode(1)[:15]
    runs = [_run(steps, 15, s) for s in ("fixed", "marginalized", "first_estimates")]
    assert runs[0] == runs[1] == runs[2]
    assert len(runs[0][-1].poses) == 15


def test_the_prior_preserves_the_accuracy_of_the_full_problem() -> None:
    steps = _episode(2)
    full = _run(steps, len(steps), "first_estimates")[-1].poses[-1]
    short = _run(steps, 3, "first_estimates")[-1]
    anchored = _run(steps, 3, "fixed")[-1]
    assert len(short.poses) == 3
    assert math.hypot(short.poses[-1].x - full.x, short.poses[-1].y - full.y) < 0.05
    # Holding a pose fixed ignores the uncertainty of everything before it.
    assert anchored.covariance[2][2] < short.covariance[2][2]


def test_the_heading_is_overconfident_when_the_prior_is_mixed_with_new_points() -> None:
    sigma = 0.2
    nees: dict[Strategy, float] = {"marginalized": 0.0, "first_estimates": 0.0}
    seeds = 8
    for seed in range(seeds):
        steps = _episode(seed)[:30]
        offset = sigma * Rng(5000 + seed).gaussian()
        for strategy in nees:
            frames = _run(steps, 5, strategy, sigma, offset)
            for step, frame in zip(steps, frames, strict=True):
                error = wrap(frame.poses[-1].theta - step.gt.theta)
                nees[strategy] += error * error / frame.covariance[2][2] / (seeds * len(steps))
    assert nees["first_estimates"] < 2.5
    assert nees["marginalized"] > 3.0 * nees["first_estimates"]


def test_landmarks_out_of_view_leave_the_window_without_a_prior() -> None:
    steps = _episode(0)
    anchored = _run(steps, 3, "fixed")
    seen = {z.id for step in steps[-3:] for z in step.obs or ()}
    assert set(anchored[-1].landmarks) == seen
    assert set(_run(steps, 3, "marginalized")[-1].landmarks) == {0, 1, 2, 3}


def test_ill_posed_problems_are_rejected() -> None:
    with pytest.raises(ValueError, match="at least 2 poses"):
        Settings(1, "fixed", Pose(0.0, 0.0, 0.0), MOTION, MOTION, SENSOR)
    residuals, state = _problem()
    flat = Residual((0,), diagonal(0.0, 1.0, 1.0), residuals[0].evaluate)
    with pytest.raises(ValueError, match="singular"):
        marginalize([flat], state, 0)
    free = Settings(3, "fixed", Pose(0.0, 0.0, 0.0), diagonal(0.0, 0.0, 0.0), MOTION, SENSOR)
    with pytest.raises(ValueError, match="do not determine"):
        SlidingWindow(free).update(Step(0, Pose(0.0, 0.0, 0.0), None, None, obs=()))
