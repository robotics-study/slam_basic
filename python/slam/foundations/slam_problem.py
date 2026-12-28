"""Uncertainty of dead reckoning, the derivation of the page "The SLAM Problem".

Odometry reports the motion u of every step in the robot frame with an independent
Gaussian error Q. Composing the reports gives the pose estimate, and first-order
propagation gives its covariance, P' = F P F^T + G Q G^T (Smith & Cheeseman, IJRR 1986).
Because det F = 1 and G Q G^T is positive semidefinite, det P and the heading variance
never decrease. The position block alone can shrink: a past heading error acts through
the lever arm to the current position, and the squared lever arms have the smallest sum
at the centroid of the path driven so far.
C++ mirror: slam/foundations/slam_problem.hpp.
"""

from __future__ import annotations

from ..core.least_squares import zeros
from ..core.pose_gaussian import PoseEstimate, propagate
from ..core.types import Pose, Twist


def dead_reckoning(
    start: Pose, odometry: list[Twist], sigma_xy: float, sigma_theta: float
) -> list[PoseEstimate]:
    """Estimates after 0, 1, ... steps. The start pose is known exactly."""
    q = zeros(3, 3)
    q[0][0] = q[1][1] = sigma_xy * sigma_xy
    q[2][2] = sigma_theta * sigma_theta
    out = [PoseEstimate(start, zeros(3, 3))]
    for u in odometry:
        out.append(propagate(out[-1], u, q))
    return out
