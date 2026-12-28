"""error_state_kf demo — assembly only (see demos/demo_common.py).

    PYTHONPATH=$PWD/python python -m slam.demos.demo_error_state_kf \
        --scenario maps/scenarios/room03_camera_imu.yaml \
        --params configs/inertial/error_state_kf.yaml \
        --trace out/trace.jsonl
"""

from __future__ import annotations

from ..inertial.error_state_kf import ErrorStateKf
from .demo_common import run


def main() -> None:
    run("error_state_kf", ErrorStateKf)


if __name__ == "__main__":
    main()
