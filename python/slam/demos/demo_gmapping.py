"""gmapping demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_gmapping \
        --scenario maps/scenarios/loop01_scan_ring.yaml \
        --params configs/filter_based/gmapping.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..filter_based.gmapping import GMapping
from .demo_common import run


def main() -> None:
    run("gmapping", GMapping)


if __name__ == "__main__":
    main()
