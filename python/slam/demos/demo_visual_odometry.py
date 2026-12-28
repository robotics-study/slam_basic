"""Visual odometry demo.

    python -m slam.demos.demo_visual_odometry --scenario S --params P [--trace OUT]
"""

from ..visual_slam.visual_odometry import VisualOdometry
from .demo_common import run

if __name__ == "__main__":
    run("visual_odometry", VisualOdometry)
