"""Reference metrics of the algorithm variants that the exported traces do not cover.

A trace is exported only for the default parameters of a config. robust_backend is eight
methods behind one parameter, and the page runs all of them, so the browser parity check
(document/scripts/check-engine-parity.mjs) compares each one with the metrics written here.

Usage: PYTHONPATH=$PWD/python python tools/web_export/export_variant_golden.py
"""

from __future__ import annotations

import json
from pathlib import Path

from slam.core.metrics import evaluate
from slam.core.params import ParamSet
from slam.core.sim import build_episode
from slam.graph_based.robust_backend import RobustBackend
from slam.maps.loader import load_scenario

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "document" / "scripts" / "variant-golden.json"

METHODS = ("quadratic", "huber", "cauchy", "switchable", "dcs", "max_mixture", "gnc", "pcm")
# Unconverged runs oscillate and amplify the last bit of sin and cos, which JavaScript does
# not share with libm, so every method is compared after a fixed small number of iterations.
MAX_ITERATIONS = 15


def main() -> None:
    golden = []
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
    OUT.write_text(json.dumps(golden, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
