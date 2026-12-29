"""lidar_odometry.fast_lio: the measurement model against finite differences, the two forms of
the Kalman gain, and the published runs with and without the IMU."""

import io
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.error_state import DIM, InertialState, plus
from slam.core.estimator import Capability, check_capabilities
from slam.core.kdtree import KdTree
from slam.core.lidar_features import Neighborhood
from slam.core.lidar_inertial import observe
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.se3 import so3_exp
from slam.core.strapdown import ImuBias, NavState
from slam.core.trace import TraceRecorder
from slam.core.types import Episode
from slam.demos.demo_common import episode_of
from slam.lidar_odometry.fast_lio import FastLio
from slam.maps.loader import Scenario, load_scenario

# (ATE, RPE) over the first four seconds of the hall.
PINNED = {
    "imu": (0.0029598002668768672, 0.0017877899009515477),
    "constant_velocity": (0.004149206050322295, 0.0028133288876041004),
}


@pytest.fixture(scope="module")
def hall() -> Scenario:
    return load_scenario(SCENARIO_DIR / "hall01_lidar_loop.yaml")


def _params(**values: str | float | int) -> ParamSet:
    params = ParamSet.from_yaml(config("fast_lio"))
    for name, value in values.items():
        params.set(name, value)
    return params


def _first(scenario: Scenario, steps: int) -> Episode:
    episode = episode_of(scenario)
    return replace(episode, steps=episode.steps[:steps])


def _faster(scenario: Scenario, factor: float) -> Scenario:
    """The same path in a shorter time."""
    assert scenario.spline is not None
    return replace(scenario, spline=replace(scenario.spline, knot=scenario.spline.knot / factor))


def _errors(episode: Episode, **values: str | float | int) -> list[float]:
    """The distance of the estimated from the true position after every step."""
    filter_ = FastLio(_params(**values))
    filter_.episode = episode
    out = []
    for step in episode.steps:
        filter_.update(step, None)
        assert filter_.filter is not None and step.gt3 is not None
        out.append(math.dist(filter_.filter.pose.t, step.gt3.t))
    return out


def test_the_information_is_the_derivative_of_the_cost() -> None:
    """Three walls given as dense grids. The cost is the sum of the squared distances over
    2 sigma^2; b is its negative gradient and lam its second derivative along the error."""
    grid = np.array([[0.25 * i, 0.25 * j] for i in range(21) for j in range(21)])
    zero = np.zeros((len(grid), 1))
    walls = np.concatenate([
        np.concatenate([zero, grid], axis=1),
        np.concatenate([grid[:, :1], zero, grid[:, 1:]], axis=1),
        np.concatenate([grid, zero], axis=1),
    ])
    nav = NavState(so3_exp((0.2, -0.1, 0.7)), (2.5, 2.4, 2.6))
    back = np.array(nav.r).reshape(3, 3)
    seen = np.array([[0.02, 2.0, 3.0], [-0.03, 3.1, 1.4], [2.2, 0.05, 3.3], [3.0, -0.01, 2.0],
                     [2.9, 1.8, 0.04], [1.6, 3.0, -0.02], [3.4, 3.2, 0.9]])
    features = (seen - np.array(nav.p)) @ back
    near, sigma = Neighborhood(10, 1.0, 1e-6), 0.1
    got = observe(nav, features, KdTree(walls), near, sigma, 0.5)
    assert got.planes == 6  # the last feature is too far from every wall

    def cost(d: list[float]) -> float:
        x = plus(InertialState(nav, ImuBias(), (0.0, 0.0, 0.0)), [*d, *([0.0] * (DIM - 6))])
        y = features[:6] @ np.array(x.nav.r).reshape(3, 3).T + np.array(x.nav.p)
        e = np.array([y[0, 0], y[1, 0], y[2, 1], y[3, 1], y[4, 2], y[5, 2]])
        return float(e @ e) / (2.0 * sigma * sigma)

    step = 1e-4
    for i in range(6):
        d = [0.0] * 6
        d[i] = step
        minus = [-v for v in d]
        assert (cost(d) - cost(minus)) / (2 * step) == pytest.approx(-got.b[i], rel=1e-5, abs=1e-4)
        if i >= 3:  # the cost is quadratic in the position alone
            second = (cost(d) - 2.0 * cost([0.0] * 6) + cost(minus)) / (step * step)
            assert second == pytest.approx(got.lam[i][i], rel=1e-5)
    for i in range(6):
        for j in range(6):
            assert got.lam[i][j] == got.lam[j][i]


def test_the_two_forms_of_the_gain_are_equal() -> None:
    rng = np.random.default_rng(1)
    half = rng.normal(size=(18, 18))
    p, h = half @ half.T, rng.normal(size=(40, 18))
    r = np.diag(rng.uniform(0.01, 0.1, 40))
    by_measurement = p @ h.T @ np.linalg.inv(h @ p @ h.T + r)
    weighted = h.T @ np.linalg.inv(r)
    by_state = np.linalg.inv(weighted @ h + np.linalg.inv(p)) @ weighted
    assert np.allclose(by_state, by_measurement, atol=1e-9)


def test_the_worked_example_of_the_gain() -> None:
    """Position and velocity with correlated errors, 100 distances with sigma = 0.1 m that
    are 0.1 m too long on average. The velocity is corrected although no point measures it."""
    p = np.array([[0.04, 0.02], [0.02, 0.04]])
    info = np.array([[100 / 0.01, 0.0], [0.0, 0.0]])
    cov = np.linalg.inv(info + np.linalg.inv(p))
    gain = cov @ np.array([1 / 0.01, 0.0])  # the column of one point
    assert gain == pytest.approx([0.009975, 0.004988], abs=5e-7)
    assert 100 * gain * 0.1 == pytest.approx([0.09975, 0.04988], abs=5e-6)
    assert np.sqrt(np.diag(cov)) == pytest.approx([0.00999, 0.1733], abs=5e-5)


def test_the_published_defaults_and_their_ranges() -> None:
    params = _params()
    assert params.section == "lidar_odometry"
    assert params.get_string("motion") == "imu"
    assert params.scenarios == ["hall01_lidar_loop", "corridor04_lidar_degenerate"]
    bad: list[tuple[str, str | float]] = [
        ("motion", "wheel"), ("compensation", "off"), ("neighbors", 2), ("sigma_plane", 0.0),
        ("iterations", 0),
    ]
    for name, value in bad:
        with pytest.raises(ParamError):
            params.set(name, value)


def test_what_the_estimator_needs() -> None:
    needed = FastLio(_params()).required_capabilities()
    assert needed == {Capability.LIDAR, Capability.IMU}
    with pytest.raises(ValueError, match="fast_lio needs imu"):
        check_capabilities("fast_lio", needed, {Capability.LIDAR})


def test_the_first_steps_of_the_hall(hall: Scenario) -> None:
    """Pinned to the double, as in the C++ test of the same name."""
    episode = _first(hall, 41)
    got = {
        motion: evaluate(FastLio(_params(motion=motion)).run(episode, None), episode)
        for motion in PINNED
    }
    assert {name: (m["ate_rmse"], m["rpe_rmse"]) for name, m in got.items()} == PINNED


def test_a_fast_turn_needs_the_imu(hall: Scenario) -> None:
    """Four times the published speed, 14.4 rad/s at the peak, until the end of the turn."""
    episode = _first(_faster(hall, 4.0), 36)
    assert max(_errors(episode)) < 0.03
    assert max(_errors(episode, motion="constant_velocity")) > 1.0
    assert max(_errors(episode, compensation="none")) > 0.5


def test_the_corridor_drifts_less_than_the_registration_alone() -> None:
    corridor = load_scenario(SCENARIO_DIR / "corridor04_lidar_degenerate.yaml")
    episode = _first(corridor, 61)
    assert max(_errors(episode)) < 0.05
    assert max(_errors(episode, motion="constant_velocity")) > 1.0


def test_without_noise_the_error_vanishes(hall: Scenario) -> None:
    """With exact ranges a neighborhood that reaches around an edge is no plane any more and
    can be excluded by a small thickness."""
    assert hall.lidar is not None and hall.imu is not None
    zero = (0.0, 0.0, 0.0)
    exact = replace(
        hall,
        lidar=replace(hall.lidar, sigma_range=0.0, resolution=1e-6),
        imu=replace(hall.imu, sigma_gyro=0.0, sigma_accel=0.0, sigma_gyro_walk=0.0,
                    sigma_accel_walk=0.0, gyro_bias=zero, accel_bias=zero),
    )
    assert max(_errors(_first(exact, 17), plane_thickness=0.001)) < 0.001


def test_a_sweep_may_span_several_steps(hall: Scenario) -> None:
    """The LiDAR turns once in two steps, so the samples of both correct its points."""
    assert hall.lidar is not None
    slow = replace(hall, lidar=replace(hall.lidar, every=2))
    assert max(_errors(_first(slow, 41))) < 0.02


def test_the_belief_and_the_map(hall: Scenario) -> None:
    episode = _first(hall, 11)
    filter_ = FastLio(_params())
    filter_.run(episode, None)
    state = filter_.filter
    assert state is not None and episode.steps[-1].imu_gt is not None
    sigma = [math.sqrt(state.belief.cov[i][i]) for i in range(DIM)]
    assert all(s > 0.0 for s in sigma)
    truth = episode.steps[-1].imu_gt
    velocity = state.belief.state.nav.v
    for i in range(3):
        assert abs(velocity[i] - truth.velocity[i]) < 5.0 * sigma[6 + i]
    assert len(np.unique(np.floor(filter_.map / 0.4), axis=0)) == len(filter_.map)
    assert state.last_update is not None and state.last_update.converged
    assert state.planes > 500


def test_the_trace_holds_both_poses(hall: Scenario) -> None:
    episode = _first(hall, 3)
    buffer = io.StringIO()
    result = FastLio(_params()).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    assert [e["event"] for e in events] == ["step_observed", "pose_estimated",
                                            "pose3_estimated"] * 3
    for event, pose in zip(events[1::3], result.poses, strict=True):
        assert event["pose"] == [pose.x, pose.y, pose.theta]
