"""fast_lio demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_fast_lio \
        --scenario maps/scenarios/hall01_lidar_loop.yaml \
        --params configs/lidar_odometry/fast_lio.yaml --trace out/trace.jsonl
"""

from __future__ import annotations

from ..lidar_odometry.fast_lio import FastLio
from .demo_common import run


def main() -> None:
    run("fast_lio", FastLio)


if __name__ == "__main__":
    main()
