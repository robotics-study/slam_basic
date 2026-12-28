"""robust_backend demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_robust_backend \
        --scenario maps/scenarios/loop01_wrong_loops.yaml \
        --params configs/graph_based/robust_backend.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..graph_based.robust_backend import RobustBackend
from .demo_common import run


def main() -> None:
    run("robust_backend", RobustBackend)


if __name__ == "__main__":
    main()
