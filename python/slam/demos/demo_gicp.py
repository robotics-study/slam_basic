"""gicp demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_gicp \
        --scenario maps/scenarios/hall01_lidar_loop.yaml \
        --params configs/registration/gicp.yaml --trace out/trace.jsonl
"""

from __future__ import annotations

from ..registration.gicp import Gicp
from .demo_common import run


def main() -> None:
    run("gicp", Gicp)


if __name__ == "__main__":
    main()
