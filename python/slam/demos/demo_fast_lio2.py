"""fast_lio2 demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_fast_lio2 \
        --scenario maps/scenarios/hall01_lidar_loop.yaml \
        --params configs/lidar_odometry/fast_lio2.yaml --trace out/trace.jsonl
"""

from __future__ import annotations

from ..lidar_odometry.fast_lio2 import FastLio2
from .demo_common import run


def main() -> None:
    run("fast_lio2", FastLio2)


if __name__ == "__main__":
    main()
