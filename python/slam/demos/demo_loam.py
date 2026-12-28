"""loam demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_loam \
        --scenario maps/scenarios/hall01_lidar_loop.yaml \
        --params configs/lidar_odometry/loam.yaml --trace out/trace.jsonl
"""

from __future__ import annotations

from ..lidar_odometry.loam import Loam
from .demo_common import run


def main() -> None:
    run("loam", Loam)


if __name__ == "__main__":
    main()
