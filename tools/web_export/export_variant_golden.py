"""Reference metrics of the algorithm variants that the exported traces do not cover.

A trace is exported only for the default parameters of a config. robust_backend is eight
methods behind one parameter, gicp three residuals, loam two variants, and fast_lio also runs
without the IMU. Their pages run all of them, so the browser parity check
(document/scripts/check-engine-parity.mjs) compares each one with the metrics written here.

Usage: PYTHONPATH=$PWD/python python tools/web_export/export_variant_golden.py
"""

from __future__ import annotations

import json
from pathlib import Path

from slam.core.metrics import evaluate
from slam.core.params import ParamSet
from slam.core.sim import build_episode
from slam.demos.demo_common import episode_of
from slam.graph_based.robust_backend import RobustBackend
from slam.lidar_odometry.fast_lio import FastLio
from slam.lidar_odometry.loam import Loam
from slam.maps.loader import load_scenario
from slam.registration.gicp import Gicp

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "document" / "scripts" / "variant-golden.json"

METHODS = ("quadratic", "huber", "cauchy", "switchable", "dcs", "max_mixture", "gnc", "pcm")
# Unconverged runs oscillate and amplify the last bit of sin and cos, which JavaScript does
# not share with libm, so every method is compared after a fixed small number of iterations.
MAX_ITERATIONS = 15
LIDAR_SCENARIO = "corridor04_lidar_degenerate"
# (config, estimator, changed parameters)
LIDAR_VARIANTS: list[tuple[str, type[Gicp | Loam | FastLio], dict[str, str | float]]] = [
    ("registration/gicp", Gicp, {"residual": "point_to_point", "stride": 16}),
    ("registration/gicp", Gicp, {"residual": "point_to_plane", "stride": 16, "min_information": 0.01}),
    ("lidar_odometry/loam", Loam, {"variant": "lego_loam"}),
    ("lidar_odometry/fast_lio", FastLio, {"motion": "constant_velocity"}),
]


def lidar_variants() -> list[dict[str, object]]:
    golden: list[dict[str, object]] = []
    episode = episode_of(load_scenario(REPO / "maps" / "scenarios" / f"{LIDAR_SCENARIO}.yaml"))
    for config, estimator, changes in LIDAR_VARIANTS:
        params = ParamSet.from_yaml(REPO / "configs" / f"{config}.yaml")
        for name, value in changes.items():
            params.set(name, value)
        metrics = evaluate(estimator(params).run(episode, None), episode)
        golden.append({
            "algo": params.algorithm, "scenario": LIDAR_SCENARIO, "params": params.values(),
            "metrics": dict(sorted(metrics.items())),
        })
    return golden


def main() -> None:
    golden: list[dict[str, object]] = []
    params = ParamSet.from_yaml(REPO / "configs" / "graph_based" / "robust_backend.yaml")
    params.set("max_iterations", MAX_ITERATIONS)
    for slug in params.scenarios:
        sc = load_scenario(REPO / "maps" / "scenarios" / f"{slug}.yaml")
        episode = build_episode(
            sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks,
            sc.sigma_xy, sc.sigma_theta, sc.seed, loops=sc.loops,
        )
        for method in METHODS:
            params.set("method", method)
            metrics = evaluate(RobustBackend(params).run(episode), episode)
            golden.append({
                "algo": "robust_backend", "scenario": slug, "params": params.values(),
                "metrics": dict(sorted(metrics.items())),
            })
    golden += lidar_variants()
    OUT.write_text(json.dumps(golden, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
