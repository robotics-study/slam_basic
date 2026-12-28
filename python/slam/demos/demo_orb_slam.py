"""ORB-SLAM demo.

    python -m slam.demos.demo_orb_slam --scenario S --params P [--trace OUT]
"""

from ..visual_slam.orb_slam import OrbSlam
from .demo_common import run

if __name__ == "__main__":
    run("orb_slam", OrbSlam)
