"""graphslam tests: the posterior over poses and landmarks and its elimination."""

from __future__ import annotations

import io
import json
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, config

from slam.core.estimator import Capability
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.sim import build_episode
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, EstimateResult
from slam.graph_based.graphslam import GraphSlam
from slam.maps.loader import load_scenario


def _params(**values: float | int) -> ParamSet:
    params = ParamSet.from_yaml(config("graphslam"))
    for key, value in values.items():
        params.set(key, value)
    return params


def _ring(noise: float = 1.0) -> Episode:
    sc = load_scenario(SCENARIO_DIR / "loop01_ring.yaml")
    sensor = replace(
        sc.sensor,
        sigma_range=noise * sc.sensor.sigma_range,
        sigma_bearing=noise * (sc.sensor.sigma_bearing or 0.0),
    )
    return build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sensor, sc.landmarks,
        noise * sc.sigma_xy, noise * sc.sigma_theta, sc.seed,
    )


def _sigmas(result: EstimateResult) -> list[float]:
    assert result.landmarks is not None
    return [s for lm in result.landmarks for s in (lm.sx, lm.sy) if s is not None]


def test_config_and_range_validation() -> None:
    params = _params()
    assert (params.algorithm, params.section) == ("graphslam", "graph_based")
    for key in ("sigma_xy", "sigma_range", "prior_sigma_xy"):
        with pytest.raises(ParamError):
            params.set(key, 0.0)
    assert GraphSlam(params).name == "graphslam"
    assert GraphSlam(params).required_capabilities() == {Capability.LANDMARKS}


def test_noise_free_run_recovers_poses_and_landmarks() -> None:
    episode = _ring(noise=0.0)
    metrics = evaluate(GraphSlam(_params()).run(episode), episode)
    assert metrics["ate_rmse"] < 1e-9 and metrics["landmark_rmse"] < 1e-9


def test_ring_accuracy_is_pinned() -> None:
    episode = _ring()
    metrics = evaluate(GraphSlam(_params()).run(episode), episode)
    assert metrics["ate_rmse"] == pytest.approx(0.160644373849695, abs=1e-7)
    assert metrics["landmark_rmse"] == pytest.approx(0.13706333871206886, abs=1e-7)


def test_prior_width_changes_the_covariance_but_not_the_estimate() -> None:
    """All other factors are invariant under a rigid motion of the world frame, so the
    minimum satisfies the prior exactly whatever its information is."""
    episode = _ring()
    narrow = GraphSlam(_params(prior_sigma_xy=0.001, prior_sigma_theta=0.001)).run(episode)
    wide = GraphSlam(_params(prior_sigma_xy=0.5, prior_sigma_theta=0.2)).run(episode)
    for a, b in zip(narrow.poses, wide.poses, strict=True):
        assert (a.x, a.y) == pytest.approx((b.x, b.y), abs=1e-6)
    assert min(_sigmas(wide)) > 0.4 > max(_sigmas(narrow))


def test_trace_order_and_landmark_ids() -> None:
    episode = _ring()
    buffer = io.StringIO()
    result = GraphSlam(_params()).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    names = [e["event"] for e in events]
    batch = names[names.index("landmarks_updated") :]
    n = batch.count("trajectory_found")
    assert batch == ["landmarks_updated", "trajectory_found"] * n + ["landmarks_updated"]
    assert result.landmarks is not None and [lm.id for lm in result.landmarks] == [0, 1, 2, 3]
    assert events[-1]["estimated"][0]["sx"] == result.landmarks[0].sx
    assert names.count("constraint_added") == 58
