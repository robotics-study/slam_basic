"""ekf_localization demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_ekf_localization \
        --scenario maps/scenarios/office01_landmarks.yaml \
        --params configs/filtering/ekf_localization.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..filtering.ekf_localization import EkfLocalization
from .demo_common import run


def main() -> None:
    run("ekf_localization", EkfLocalization)


if __name__ == "__main__":
    main()
