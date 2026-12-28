"""fastslam_1 demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_fastslam_1 \
        --scenario maps/scenarios/office01_landmarks.yaml \
        --params configs/filter_based/fastslam_1.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..filter_based.fastslam_1 import FastSlam1
from .demo_common import run


def main() -> None:
    run("fastslam_1", FastSlam1)


if __name__ == "__main__":
    main()
