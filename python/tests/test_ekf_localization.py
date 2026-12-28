"""ekf_localization tests: the noise-free limit, agreement of the first correction with the
information form, the behavior of the covariance between landmarks, consistency over many
seeds and the pinned runs that the C++ test repeats."""

import dataclasses
import io
import json
import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.geometry import wrap
from slam.core.metrics import ate_rmse, evaluate, nees, nees_bounds
from slam.core.params import ParamError, ParamSet
from slam.core.pose_gaussian import innovation
from slam.core.trace import TraceRecorder
from slam.core.types import EstimateResult, Pose
from slam.demos.demo_common import episode_of
from slam.filtering.ekf_localization import EkfLocalization
from slam.maps.loader import Scenario, load_scenario


def scenario(name: str) -> Scenario:
    return load_scenario(SCENARIO_DIR / f"{name}.yaml")


def declared(sc: Scenario, **values: float) -> ParamSet:
    params = ParamSet.from_yaml(config("ekf_localization"))
    start = episode_of(sc).steps[0].gt
    params.set("x0", start.x)
    params.set("y0", start.y)
    params.set("theta_deg", math.degrees(start.theta))
    for key, value in values.items():
        params.set(key, value)
    return params


def test_config_and_range_validation() -> None:
    params = ParamSet.from_yaml(config("ekf_localization"))
    assert params.section == "filtering"
    assert params.scenarios == ["office01_landmarks", "loop01_ring"]
    for key, bad in (("sigma_xy", -0.1), ("start_sigma_xy", -1.0), ("sigma_bearing", 0.0)):
        with pytest.raises(ParamError):
            params.set(key, bad)


def test_noise_free_odometry_and_a_known_start_give_the_true_path() -> None:
    sc = dataclasses.replace(scenario("loop01_ring"), sigma_xy=0.0, sigma_theta=0.0)
    params = declared(sc, start_sigma_xy=0.0, start_sigma_theta=0.0, sigma_xy=0.0, sigma_theta=0.0)
    episode = episode_of(sc)
    result = EkfLocalization(params).run(episode)
    assert ate_rmse(result.poses, [s.gt for s in episode.steps]) < 1e-12


def test_the_first_correction_is_the_information_form() -> None:
    sc = scenario("office01_landmarks")
    first = episode_of(sc)
    episode = dataclasses.replace(first, steps=first.steps[:1])
    estimator = EkfLocalization(declared(sc))
    estimator.run(episode)
    assert episode.steps[0].obs is not None and episode.landmarks is not None
    information = np.diag([1 / 0.3**2, 1 / 0.3**2, 1 / 0.15**2])
    for o in episode.steps[0].obs:
        h = np.array(innovation(Pose(0.875, 4.625, 0.0), episode.landmarks[o.id], 0.0, 0.0).h)
        information += h.T @ np.diag([1 / 0.05**2, 1 / 0.03**2]) @ h
    expected = np.linalg.inv(information)
    assert np.array(estimator.estimate.covariance) == pytest.approx(expected, rel=1e-9)


def test_the_uncertainty_grows_exactly_while_no_landmark_is_seen() -> None:
    sc = scenario("loop01_ring")
    episode = episode_of(sc)
    # Drop the observations of ten steps in the middle.
    steps = tuple(
        dataclasses.replace(s, obs=()) if 20 <= s.t < 30 else s for s in episode.steps
    )
    buffer = io.StringIO()
    EkfLocalization(declared(sc)).run(
        dataclasses.replace(episode, steps=steps), TraceRecorder(buffer)
    )
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    assert [e["event"] for e in events[:3]] == ["step_observed", "pose_estimated", "step_observed"]
    # The heading variance is a sum in the blind steps; the position covariance also grows.
    heading = [e["cov"][2] ** 2 for e in events if e["event"] == "pose_estimated"]
    area = [
        e["cov"][0] * e["cov"][1] * math.sqrt(1 - e["rho"] ** 2)
        for e in events if e["event"] == "pose_estimated"
    ]  # fmt: skip
    for t in range(20, 30):
        assert heading[t] == pytest.approx(heading[t - 1] + 0.035**2)
        assert area[t] > area[t - 1]
    assert area[30] < area[29] and heading[30] < heading[29]


def test_the_filter_is_consistent() -> None:
    sc = scenario("office01_landmarks")
    runs = 50
    total = 0.0
    for seed in range(1, runs + 1):
        episode = episode_of(dataclasses.replace(sc, seed=seed))
        # A start pose known exactly: its declared covariance would not match an error of zero.
        estimator = EkfLocalization(declared(sc, start_sigma_xy=0.0, start_sigma_theta=0.0))
        pose = estimator.run(episode).poses[-1]
        gt = episode.steps[-1].gt
        error = [pose.x - gt.x, pose.y - gt.y, wrap(pose.theta - gt.theta)]
        total += nees(error, estimator.estimate.covariance)
    low, high = nees_bounds(3, runs, 0.99)
    assert low < total / runs < high


def test_a_scenario_without_a_landmark_map_is_rejected() -> None:
    sc = scenario("office01_landmarks")
    episode = dataclasses.replace(episode_of(sc), landmarks=None)
    with pytest.raises(ValueError, match="landmark map"):
        EkfLocalization(declared(sc)).run(episode)


@pytest.mark.parametrize(
    ("name", "expected"),
    [
        ("office01_landmarks", {"ate_rmse": 0.03917082872372606, "rpe_rmse": 0.04927079926942015}),
        ("loop01_ring", {"ate_rmse": 0.05089241905241553, "rpe_rmse": 0.061774694599491003}),
    ],
)
def test_pinned_runs(name: str, expected: dict[str, float]) -> None:
    sc = scenario(name)
    episode = episode_of(sc)
    result: EstimateResult = EkfLocalization(declared(sc)).run(episode)
    assert evaluate(result, episode) == expected
