"""Write a scenario's input stream as a trace, without running an estimator.

The trace holds run_started and one step_observed per step. It is the reference the C++
and TypeScript simulators are compared against, and replay.py draws it like any other.
"""

from __future__ import annotations

import argparse

from ..core.trace import open_trace
from ..maps.loader import load_scenario
from .demo_common import episode_of, start_trace


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="slam input stream demo")
    parser.add_argument("--scenario", required=True, help="scenario yaml path")
    parser.add_argument("--trace", required=True, help="output trace jsonl path")
    args = parser.parse_args(argv)
    scenario = load_scenario(args.scenario)
    episode = episode_of(scenario)
    with open_trace(args.trace) as recorder:
        start_trace(recorder, "episode", args.scenario, {}, scenario, episode)
        for step in episode.steps:
            recorder.step_observed(step)


if __name__ == "__main__":
    main()
