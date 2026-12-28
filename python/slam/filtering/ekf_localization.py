"""ekf_localization — pose tracking on a known landmark map with the extended Kalman filter
(Leonard & Durrant-Whyte, T-RA 1991; Thrun, Burgard & Fox 2005, Section 7.4).

The map is the list of landmark positions and the association is given: an observation
carries the id of its landmark. The state is the pose alone, so the cost of a step grows
only with the number of landmarks seen in it.

  t = 0    the start pose with covariance diag(start_sigma_xy^2, start_sigma_xy^2,
           start_sigma_theta^2).
  t >= 1   prediction with the odometry command, noise diag(sigma_xy^2, sigma_xy^2,
           sigma_theta^2) in the robot frame (core/pose_gaussian.propagate).
  every t  one correction with all observations of the step stacked into a single
           measurement (core/pose_gaussian.correct). The Jacobians of all rows are
           evaluated at the prediction, so the order of the observations does not matter.

C++ mirror: filtering/ekf_localization.hpp, the same operations in the same order.
"""

from __future__ import annotations

import math

from ..core.estimator import Capability, Estimator
from ..core.params import ParamSet
from ..core.pose_gaussian import PoseEstimate, correct, deviations, innovation, propagate
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Point, Pose, Step


def _diagonal(sigma_xy: float, sigma_theta: float) -> list[list[float]]:
    """Covariance of independent errors in x, y and theta."""
    xy = sigma_xy * sigma_xy
    return [[xy, 0.0, 0.0], [0.0, xy, 0.0], [0.0, 0.0, sigma_theta * sigma_theta]]


class EkfLocalization(Estimator):
    """EKF over the pose, corrected by landmarks of known position."""

    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._estimate = PoseEstimate(
            Pose(
                params.get_float("x0"),
                params.get_float("y0"),
                math.radians(params.get_float("theta_deg")),
            ),
            _diagonal(params.get_float("start_sigma_xy"), params.get_float("start_sigma_theta")),
        )
        self._q = _diagonal(params.get_float("sigma_xy"), params.get_float("sigma_theta"))
        sigma_range = params.get_float("sigma_range")
        sigma_bearing = params.get_float("sigma_bearing")
        self._r = [sigma_range * sigma_range, sigma_bearing * sigma_bearing]
        self._poses: list[Pose] = []

    @property
    def name(self) -> str:
        return "ekf_localization"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LANDMARKS}

    @property
    def estimate(self) -> PoseEstimate:
        """The pose and its covariance after the last step."""
        return self._estimate

    def _map(self) -> tuple[Point, ...]:
        if self.episode is None or self.episode.landmarks is None:
            raise ValueError("ekf_localization needs a scenario with a landmark map")
        return self.episode.landmarks

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        if step.odom is not None:
            self._estimate = propagate(self._estimate, step.odom, self._q)
        landmarks = self._map()
        pose = self._estimate.pose
        seen = [innovation(pose, landmarks[o.id], o.range, o.bearing) for o in step.obs or ()]
        self._estimate = correct(self._estimate, seen, self._r)
        self._poses.append(self._estimate.pose)
        if recorder is not None:
            sd, rho = deviations(self._estimate.covariance)
            recorder.pose_estimated(step.t, self._estimate.pose, sd, rho)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        return EstimateResult(poses=tuple(self._poses))
