"""spa demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_spa \
        --scenario maps/scenarios/loop01_ring.yaml \
        --params configs/graph_based/spa.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..graph_based.spa import Spa
from .demo_common import run


def main() -> None:
    run("spa", Spa)


if __name__ == "__main__":
    main()
