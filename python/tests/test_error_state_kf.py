"""inertial.error_state_kf: accuracy, the exact limit, the camera model, the gate, and
where the error-state EKF and the iterated update part."""

import io
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.error_state import DIM, InertialState, minus, plus
from slam.core.estimator import Capability
from slam.core.metrics import evaluate, nees
from slam.core.params import ParamError, ParamSet
from slam.core.strapdown import ImuBias, NavState
from slam.core.trace import TraceRecorder
from slam.core.types import CameraConfig, Episode, Feature, Pose3, StartState
from slam.demos.demo_common import episode_of
from slam.inertial.error_state_kf import ErrorStateKf, pixel_error, squared_distance
from slam.maps.loader import Scenario, load_scenario

PATH = SCENARIO_DIR / "room03_camera_imu.yaml"


@pytest.fixture(scope="module")
def scenario() -> Scenario:
    return load_scenario(PATH)


@pytest.fixture(scope="module")
def episode(scenario: Scenario) -> Episode:
    return episode_of(scenario)


def _filter(**values: float) -> ErrorStateKf:
    params = ParamSet.from_yaml(config("error_state_kf"))
    for key, value in values.items():
        params.set(key, value)
    return ErrorStateKf(params)


def _ate(episode: Episode, **values: float) -> float:
    return evaluate(_filter(**values).run(episode), episode)["ate_rmse"]


def test_the_published_run(episode: Episode) -> None:
    metrics = evaluate(_filter().run(episode), episode)
    assert metrics["ate_rmse"] == pytest.approx(0.006377550582070306, abs=1e-12)
    assert metrics["rpe_rmse"] == pytest.approx(0.004016673938197389, abs=1e-12)


def test_a_wrong_heading_defeats_the_ekf_but_not_the_iterated_update(episode: Episode) -> None:
    assert _ate(episode, iterations=1, yaw_error_deg=0.0) < 0.01
    assert _ate(episode, iterations=1) > 1.0
    assert _ate(episode, iterations=20, yaw_error_deg=60.0, sigma_yaw_deg=60.0) < 0.01


def test_without_noise_the_filter_stays_on_the_true_trajectory(scenario: Scenario) -> None:
    assert scenario.imu is not None and scenario.camera is not None and scenario.spline is not None
    exact = replace(
        scenario,
        spline=replace(scenario.spline, control=scenario.spline.control[:13]),
        imu=replace(scenario.imu, sigma_gyro=0.0, sigma_accel=0.0, sigma_gyro_walk=0.0,
                    sigma_accel_walk=0.0, gyro_bias=(0.0,) * 3, accel_bias=(0.0,) * 3),
        camera=replace(scenario.camera, sigma_pixel=0.0, p_outlier=0.0),
    )  # fmt: skip
    # Only the integration error of the 200 Hz samples remains.
    assert _ate(episode_of(exact), yaw_error_deg=0.0) < 2e-4
    # From a wrong heading the exact pixels lead back to the same trajectory.
    assert _ate(episode_of(exact)) < 2e-4


def test_the_covariance_describes_the_error(episode: Episode) -> None:
    filt = _filter()
    filt.episode = episode
    values = []
    for step in episode.steps:
        filt.update(step, None)
        belief = filt.belief
        assert belief is not None and step.gt3 is not None and step.imu_gt is not None
        truth = InertialState(
            NavState(step.gt3.r, step.gt3.t, step.imu_gt.velocity),
            ImuBias(step.imu_gt.gyro_bias, step.imu_gt.accel_bias),
            belief.state.gravity,
        )
        values.append(nees(minus(truth, belief.state)[:15], [r[:15] for r in belief.cov[:15]]))
    # Mean 15 for a consistent filter; the values of one run are strongly correlated.
    assert 8 < float(np.mean(values)) < 25


def test_pixel_error_and_its_jacobian() -> None:
    camera = CameraConfig(640, 480, 420.0, 410.0, 320.0, 240.0, 0.1, math.inf, 1.0)
    mount = Pose3((0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0), (0.15, 0.0, 0.1))
    x = plus(InertialState(NavState(), ImuBias(), (0.0, 0.0, -9.81)), [0.1] * DIM)
    point, seen = (3.0, 0.5, 0.4), Feature(300.0, 250.0, id=0)
    found = pixel_error(camera, mount, x.nav, point, seen)
    assert found is not None
    for k in range(6):
        ends = []
        for h in (1e-6, -1e-6):
            moved = plus(x, [h if i == k else 0.0 for i in range(DIM)])
            end = pixel_error(camera, mount, moved.nav, point, seen)
            assert end is not None
            ends.append(end[0])
        numeric = [-(a - b) / 2e-6 for a, b in zip(*ends, strict=True)]
        assert [row[k] for row in found[1]] == pytest.approx(numeric, abs=1e-4)
    assert pixel_error(camera, mount, x.nav, (-3.0, 0.0, 0.0), seen) is None


def test_the_gate_uses_the_innovation_covariance() -> None:
    rng = np.random.default_rng(1)
    a, h = rng.normal(size=(DIM, DIM)), rng.normal(size=(2, 6))
    p = a @ a.T
    r = np.array([0.7, -1.2])
    s = h @ p[:6, :6] @ h.T + 0.5 * np.eye(2)
    got = squared_distance(r.tolist(), h.tolist(), p.tolist(), 0.5)
    assert got == pytest.approx(float(r @ np.linalg.solve(s, r)), rel=1e-12)


def test_wrong_matches_are_rejected(episode: Episode) -> None:
    filt = _filter(yaw_error_deg=0.0, sigma_yaw_deg=1.0)
    filt.episode = episode
    wrong = kept_wrong = right = kept_right = 0
    for step in episode.steps[:60]:
        if step.features is not None and filt.belief is not None and step.feature_ids is not None:
            predicted = filt.predict(step)
            kept = filt.accepted(predicted, step.features)
            for f, true_id in zip(step.features, step.feature_ids, strict=True):
                if true_id < 0:
                    wrong += 1
                    kept_wrong += f in kept
                else:
                    right += 1
                    kept_right += f in kept
        filt.update(step, None)
    assert wrong > 15 and kept_wrong <= 1
    assert kept_right > 0.98 * right


def test_what_the_filter_needs_and_rejects(episode: Episode, scenario: Scenario) -> None:
    filt = _filter()
    assert filt.name == "error_state_kf"
    assert filt.required_capabilities() == {
        Capability.IMU, Capability.CAMERA, Capability.CAMERA_IDS,
    }  # fmt: skip
    with pytest.raises(ValueError, match="needs a start state"):
        filt.run(replace(episode, start=None))
    anonymous = replace(episode.steps[0], features=(Feature(1.0, 2.0),))
    with pytest.raises(ValueError, match="features with ids"):
        filt.run(replace(episode, steps=(anonymous,)))
    with pytest.raises(ParamError):
        _filter(iterations=0)


def test_the_start_carries_the_yaw_error_about_the_vertical(episode: Episode) -> None:
    assert episode.start is not None
    declared = StartState(Pose3(episode.start.pose.r, (1.0, 2.0, 3.0)), (0.1, 0.0, 0.0))
    belief = _filter(yaw_error_deg=30.0, sigma_yaw_deg=30.0, sigma_tilt_deg=0.0).start(declared)
    d = minus(replace(belief.state, nav=NavState(declared.pose.r, declared.pose.t)), belief.state)
    # The true orientation is one standard deviation away.
    angle = np.array(d[:3])
    cov = np.array([row[:3] for row in belief.cov[:3]])
    assert float(angle @ angle) == pytest.approx(math.radians(30) ** 2)
    assert float(angle @ cov @ angle) == pytest.approx(math.radians(30) ** 4)


def test_the_trace_holds_the_planar_pose_and_the_camera_pose(episode: Episode) -> None:
    out = io.StringIO()
    short = replace(episode, steps=episode.steps[:3])
    result = _filter().run(short, TraceRecorder(out))
    events = [json.loads(line) for line in out.getvalue().splitlines()]
    kinds = ["step_observed", "pose_estimated", "pose3_estimated"]
    assert [e["event"] for e in events] == kinds * 3
    for t in range(3):
        planar, spatial = events[3 * t + 1], events[3 * t + 2]
        pose = result.poses[t]
        assert planar["pose"] == [pose.x, pose.y, pose.theta]
        assert len(planar["cov"]) == 3 and 0.0 < planar["cov"][2] < math.radians(2)
        gt = events[3 * t]["gt3"][:3]
        # The camera sits 0.15 m ahead of the body and 0.1 m above it.
        assert math.dist(spatial["pose3"][:3], gt) == pytest.approx(math.hypot(0.15, 0.1), abs=0.03)
