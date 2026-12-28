"""graphslam — GraphSLAM (Thrun & Montemerlo, IJRR 2006): the full SLAM posterior over the
whole trajectory and all landmarks as one sparse least squares problem.

The negative log posterior is a sum with one term per factor: a prior on the first pose,
one factor per odometry command and one per range-bearing observation. Correspondences
are given (the observation carries the landmark id). `finalize` linearizes all factors and
solves the normal equations with the landmarks eliminated first. No two landmarks share a
factor, so their part of the information matrix is block diagonal, and eliminating them
leaves the reduced system over the poses that GraphSLAM solves; back substitution then
recovers the landmarks.
"""

from __future__ import annotations

import math

from ..core.estimator import Capability, Estimator
from ..core.factors import (
    bearing_range_residual,
    between_residual,
    diagonal,
    point_variable,
    pose_information,
    pose_variable,
    prior_residual,
    to_pose,
)
from ..core.geometry import pose_compose, robot_to_world
from ..core.least_squares import (
    Iteration,
    Options,
    Residual,
    Variable,
    build_system,
    factorize,
    optimize,
)
from ..core.params import ParamSet
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, LandmarkEstimate, Point, Pose, Step


class GraphSlam(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._start = Pose(
            params.get_float("x0"),
            params.get_float("y0"),
            math.radians(params.get_float("theta_deg")),
        )
        self._prior = pose_information(
            params.get_float("prior_sigma_xy"), params.get_float("prior_sigma_theta")
        )
        self._motion = pose_information(
            params.get_float("sigma_xy"), params.get_float("sigma_theta")
        )
        sigma_range = params.get_float("sigma_range")
        sigma_bearing = params.get_float("sigma_bearing")
        self._sensor = diagonal(
            1.0 / (sigma_range * sigma_range), 1.0 / (sigma_bearing * sigma_bearing)
        )
        self._max_iterations = params.get_int("max_iterations")
        self._step_tolerance = params.get_float("step_tolerance")
        self._poses: list[Pose] = []
        self._landmarks: list[Point] = []  # initial guesses, in order of first observation
        self._ids: list[int] = []
        # (step, slot, range, bearing); the variable index of a landmark is only known
        # once the number of poses is.
        self._observations: list[tuple[int, int, float, float]] = []
        self._odometry: list[Residual] = []

    @property
    def name(self) -> str:
        return "graphslam"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LANDMARKS}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        """Extend the graph; the initial guess is dead reckoning and, for a landmark, its
        first observation placed at that pose."""
        if step.odom is None:
            pose = self._start
        else:
            pose = pose_compose(self._poses[-1], step.odom)
            self._odometry.append(
                between_residual(step.t - 1, step.t, step.odom, self._motion)
            )
        self._poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
            if step.odom is not None:
                recorder.constraint_added(step.t - 1, step.t, step.odom)
        assert step.obs is not None  # guaranteed by the LANDMARKS capability
        for obs in step.obs:
            if obs.id not in self._ids:
                self._ids.append(obs.id)
                local = (obs.range * math.cos(obs.bearing), obs.range * math.sin(obs.bearing))
                self._landmarks.append(robot_to_world(local, pose))
            self._observations.append(
                (step.t, self._ids.index(obs.id), obs.range, obs.bearing)
            )

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        n = len(self._poses)
        variables: list[Variable] = [pose_variable(pose) for pose in self._poses]
        variables += [point_variable(x, y) for x, y in self._landmarks]
        residuals = [prior_residual(0, self._start, self._prior)]
        residuals += self._odometry
        residuals += [
            bearing_range_residual(t, n + slot, z_range, z_bearing, self._sensor)
            for t, slot, z_range, z_bearing in self._observations
        ]
        landmarks_first = [*range(n, len(variables)), *range(n)]
        options = Options(
            max_iterations=self._max_iterations,
            step_tolerance=self._step_tolerance,
            order=landmarks_first,
        )
        result = optimize(variables, residuals, options)
        if recorder is not None:
            self._emit_iterates(result.history, recorder)
        factor = factorize(build_system(variables, residuals, result.state), landmarks_first)
        assert factor is not None  # the prior and the odometry reach every pose
        estimates: list[LandmarkEstimate] = []
        for slot, lm_id in enumerate(self._ids):
            x, y = result.state[n + slot]
            cov = factor.covariance(n + slot, n + slot)
            estimates.append(
                LandmarkEstimate(lm_id, x, y, math.sqrt(cov[0][0]), math.sqrt(cov[1][1]))
            )
        estimates.sort(key=lambda e: e.id)
        if recorder is not None:
            recorder.landmarks_updated(n - 1, estimates)
        return EstimateResult(
            poses=tuple(to_pose(value) for value in result.state[:n]),
            landmarks=tuple(estimates),
        )

    def _emit_iterates(self, history: list[Iteration], recorder: TraceRecorder) -> None:
        n = len(self._poses)
        for iteration in history:
            if not iteration.accepted:
                continue
            landmarks = [
                LandmarkEstimate(lm_id, value[0], value[1])
                for lm_id, value in zip(self._ids, iteration.state[n:], strict=True)
            ]
            recorder.landmarks_updated(n - 1, sorted(landmarks, key=lambda e: e.id))
            recorder.trajectory_found([to_pose(value) for value in iteration.state[:n]])

