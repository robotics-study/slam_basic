"""spa tests: the pose graph, its closed-form special cases and the ring scenario."""

from __future__ import annotations

import io
import json
import math
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, config

from slam.core.estimator import Capability
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.sim import build_episode
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, LoopClosure, Pose, Step, Twist
from slam.graph_based.spa import Spa
from slam.maps.loader import load_scenario


def _params(**values: float | int | str) -> ParamSet:
    params = ParamSet.from_yaml(config("spa"))
    for key, value in values.items():
        params.set(key, value)
    return params


def _ring(seed: int | None = None, noise: float = 1.0) -> Episode:
    sc = load_scenario(SCENARIO_DIR / "loop01_ring.yaml")
    assert sc.loops is not None
    loops = replace(
        sc.loops, sigma_xy=noise * sc.loops.sigma_xy, sigma_theta=noise * sc.loops.sigma_theta
    )
    return build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks,
        noise * sc.sigma_xy, noise * sc.sigma_theta, sc.seed if seed is None else seed, loops=loops,
    )


def _line(odometry: list[float], loop: float) -> Episode:
    """Nodes on the x axis with one loop closure between the first and the last."""
    last = len(odometry)
    steps = [Step(0, Pose(0.0, 0.0, 0.0), None, None, None, loops=())]
    for t, u in enumerate(odometry, start=1):
        loops = (LoopClosure(0, Twist(loop, 0.0, 0.0)),) if t == last else ()
        steps.append(Step(t, Pose(float(t), 0.0, 0.0), Twist(u, 0.0, 0.0), None, None, loops=loops))
    return Episode(tuple(steps), None, load_scenario(SCENARIO_DIR / "loop01_ring.yaml").grid)


def test_config_and_range_validation() -> None:
    params = _params()
    assert (params.algorithm, params.section) == ("spa", "graph_based")
    assert params.scenarios == ["loop01_ring"]
    for key, bad in (("sigma_xy", 0.0), ("loop_sigma_theta", 0.0), ("method", "dogleg")):
        with pytest.raises(ParamError):
            params.set(key, bad)
    assert Spa(params).name == "spa"
    assert Spa(params).required_capabilities() == {Capability.LOOP_CLOSURES}


@pytest.mark.parametrize("method", ["lm", "gn"])
def test_line_with_equal_information_spreads_the_loop_error_evenly(method: str) -> None:
    """Odometry says 1 + 1, the loop says 2.3: three equal edges share the error 0.3."""
    values = {"x0": 0.0, "y0": 0.0, "theta_deg": 0.0, "loop_sigma_xy": 0.05, "method": method}
    result = Spa(_params(**values)).run(_line([1.0, 1.0], 2.3))
    assert [p.x for p in result.poses] == pytest.approx([0.0, 1.1, 2.2], abs=1e-9)


def test_line_with_a_twice_as_accurate_loop() -> None:
    """Halving sigma quadruples the information: the loop keeps 1/9 of the error."""
    values = {"x0": 0.0, "y0": 0.0, "theta_deg": 0.0, "loop_sigma_xy": 0.025}
    result = Spa(_params(**values)).run(_line([1.0, 1.0], 2.3))
    expected = [0.0, 1.0 + 0.4 / 3.0, 2.0 + 0.8 / 3.0]
    assert [p.x for p in result.poses] == pytest.approx(expected, abs=1e-9)


def test_noise_free_run_recovers_ground_truth() -> None:
    episode = _ring(noise=0.0)
    metrics = evaluate(Spa(_params()).run(episode), episode)
    assert metrics["ate_rmse"] < 1e-9


def test_without_iterations_the_result_is_dead_reckoning() -> None:
    episode = _ring()
    metrics = evaluate(Spa(_params(max_iterations=0)).run(episode), episode)
    assert metrics["ate_rmse"] == pytest.approx(0.29427897349409604, abs=1e-12)


def test_ring_accuracy_is_pinned_and_both_methods_agree() -> None:
    episode = _ring()
    lm = evaluate(Spa(_params()).run(episode), episode)["ate_rmse"]
    gn = evaluate(Spa(_params(method="gn")).run(episode), episode)["ate_rmse"]
    assert lm == pytest.approx(0.22125457395892176, abs=1e-9)
    assert gn == pytest.approx(lm, abs=1e-6)


def test_loop_closures_reduce_the_median_error_over_seeds() -> None:
    before, after = [], []
    for seed in range(1, 10):
        episode = _ring(seed)
        before.append(evaluate(Spa(_params(max_iterations=0)).run(episode), episode)["ate_rmse"])
        after.append(evaluate(Spa(_params()).run(episode), episode)["ate_rmse"])
    assert sorted(after)[4] < 0.6 * sorted(before)[4]


def test_trace_holds_the_graph_and_one_trajectory_per_iterate() -> None:
    episode = _ring()
    buffer = io.StringIO()
    result = Spa(_params()).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    edges = [e for e in events if e["event"] == "constraint_added"]
    assert [(e["i"], e["j"]) for e in edges if "loop" not in e] == [(t, t + 1) for t in range(58)]
    assert [(e["i"], e["j"]) for e in edges if e.get("loop")] == [(0, 57), (0, 58)]
    found = [e for e in events if e["event"] == "trajectory_found"]
    guess = [e["pose"] for e in events if e["event"] == "pose_estimated"]
    assert found[0]["poses"] == guess  # the initial guess is dead reckoning
    assert found[-1]["poses"] == [[p.x, p.y, p.theta] for p in result.poses]
    assert all("loop_weights" not in e for e in found)
    assert found[-1]["poses"][0] == [1.875, 1.375, math.pi / 2.0]  # the fixed pose
