"""graphslam demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_graphslam \
        --scenario maps/scenarios/loop01_ring.yaml \
        --params configs/graph_based/graphslam.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..graph_based.graphslam import GraphSlam
from .demo_common import run


def main() -> None:
    run("graphslam", GraphSlam)


if __name__ == "__main__":
    main()
