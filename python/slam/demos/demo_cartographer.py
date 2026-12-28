"""cartographer demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_cartographer \
        --scenario maps/scenarios/loop01_scan_ring.yaml \
        --params configs/graph_based/cartographer.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..graph_based.cartographer import Cartographer
from .demo_common import run


def main() -> None:
    run("cartographer", Cartographer)


if __name__ == "__main__":
    main()
