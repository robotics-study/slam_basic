"""Shared demo scaffolding: arg parsing + run flow for single-robot estimators.

Demos are assembly only — they wire params + scenario + estimator and emit the two
events the estimator cannot: `run_started` (scenario path / seed / sensor snapshot,
known only here) and `run_finished` (the metrics computed from the result against
ground truth). Everything between them is emitted by the estimator through the base
Estimator.run template. A stochastic algorithm's `seed` param receives the scenario
seed verbatim — sim noise and algorithm-internal streams then share the seed value
but stay independent streams (spec/data_formats.md). Sensor params follow the same
injection contract: a declared beams/fov_deg/range_max/sigma_range/sigma_bearing/
p_detect/false_rate param is filled from the scenario's sensor block, and declaring a field the
scenario lacks is an error. The start pose is known by assumption, so x0/y0/theta_deg
are filled from the first ground-truth pose, which lets one config run on scenarios
that start in different places.
"""

from __future__ import annotations

import argparse
import json
import math
from collections.abc import Callable, Mapping

from ..core.estimator import Estimator, check_capabilities, provided_capabilities
from ..core.metrics import evaluate
from ..core.params import ParamSet, ParamValue
from ..core.sim import build_episode
from ..core.trace import TraceRecorder, open_trace
from ..core.types import Episode
from ..maps.loader import Scenario, load_scenario


def _parse_args(name: str) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=f"slam {name} demo")
    parser.add_argument("--scenario", required=True, help="scenario yaml path")
    parser.add_argument("--params", required=True, help="algorithm config yaml path")
    parser.add_argument("--trace", required=True, help="output trace jsonl path")
    return parser.parse_args()


def episode_of(scenario: Scenario) -> Episode:
    """The input stream a scenario file defines."""
    return build_episode(
        scenario.grid,
        list(scenario.waypoints),
        scenario.step_meters,
        scenario.sensor,
        scenario.landmarks,
        scenario.sigma_xy,
        scenario.sigma_theta,
        scenario.seed,
        loops=scenario.loops,
        camera=scenario.camera,
        points=scenario.points,
        poses3=scenario.poses3,
        spline=scenario.spline,
        imu=scenario.imu,
        world=scenario.world,
        lidar=scenario.lidar,
    )


def start_trace(
    recorder: TraceRecorder, algorithm: str, path: str, params: Mapping[str, ParamValue],
    scenario: Scenario, episode: Episode,
) -> None:
    """Emit run_started with everything the scenario declares."""
    recorder.run_started(
        algorithm, path, params, scenario.seed,
        scenario.sensor, scenario.landmarks, scenario.camera, episode.points,
        tick=None if scenario.spline is None else scenario.spline.tick,
        imu=scenario.imu,
        lidar=scenario.lidar,
    )


def run(name: str, factory: Callable[[ParamSet], Estimator]) -> None:
    args = _parse_args(name)
    params = ParamSet.from_yaml(args.params)
    scenario = load_scenario(args.scenario)
    # A stochastic algorithm declares its own `seed` param; the demo injects the
    # scenario seed verbatim (contract — see module docstring).
    if params.has("seed"):
        params.set("seed", scenario.seed)
    # Sensor params follow the same injection contract as seed: an algorithm sees the
    # sensor ONLY through declared params, never by reading the scenario itself.
    # Declaring a field the scenario's sensor lacks is an error — no silent defaults.
    sensor = scenario.sensor
    sensor_fields = {
        "beams": sensor.beams,
        "fov_deg": sensor.fov_deg,
        "range_max": sensor.range_max,
        "sigma_range": sensor.sigma_range,
        "sigma_bearing": sensor.sigma_bearing,
        "p_detect": sensor.p_detect,
        "false_rate": sensor.false_rate,
    }
    camera_keys = ("width", "height", "fx", "fy", "cx", "cy", "sigma_pixel", "baseline")
    sensor_fields.update({key: getattr(scenario.camera, key, None) for key in camera_keys})
    imu_keys = ("sigma_gyro", "sigma_accel", "sigma_gyro_walk", "sigma_accel_walk", "gravity")
    sensor_fields.update({key: getattr(scenario.imu, key, None) for key in imu_keys})
    sensor_fields["tick"] = getattr(scenario.spline, "tick", None)
    sensor_fields["lidar_sigma_range"] = getattr(scenario.lidar, "sigma_range", None)
    for key, field in sensor_fields.items():
        if params.has(key):
            if field is None:
                raise ValueError(f"demo: {name} declares '{key}' but {args.scenario} has none")
            params.set(key, field)
    episode = episode_of(scenario)
    start = episode.steps[0].gt
    for key, value in (("x0", start.x), ("y0", start.y), ("theta_deg", math.degrees(start.theta))):
        if params.has(key):
            params.set(key, value)
    estimator = factory(params)
    provided = provided_capabilities(
        scenario.sensor, scenario.loops, scenario.camera, scenario.imu, scenario.lidar
    )
    check_capabilities(name, estimator.required_capabilities(), provided)
    with open_trace(args.trace) as recorder:
        start_trace(recorder, estimator.name, args.scenario, params.values(), scenario, episode)
        result = estimator.run(episode, recorder)
        metrics = evaluate(result, episode)
        recorder.run_finished(metrics)
    # One-line JSON on stdout (bench + web export read it): algorithm first, then
    # metric keys SORTED — the same byte order C++'s std::map iteration emits.
    print(json.dumps({"algorithm": name, **dict(sorted(metrics.items()))}))
