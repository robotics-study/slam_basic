"""spa — Sparse Pose Adjustment (Konolige, Grisetti, Kümmerle, Burgard, Limketkai &
Vincent, IROS 2010): nonlinear least squares over the poses of the whole trajectory.

Nodes are the poses of all steps, edges are relative poses: the odometry between
consecutive steps and the loop closures the front end reports. Each step only extends the
graph. `finalize` minimizes the sum of squared Mahalanobis errors of all edges with
Levenberg-Marquardt (or Gauss-Newton) on the sparse normal equations. The first pose is
held fixed, which removes the three-dimensional null space of the information matrix.

The loop closures are inputs. Finding them is the task of a front end, and this estimator
trusts every one of them.
"""

from __future__ import annotations

import math

from ..core.estimator import Capability, Estimator
from ..core.factors import pose_information, to_pose
from ..core.least_squares import Options, optimize
from ..core.params import ParamSet
from ..core.pose_graph import PoseGraph
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Step


class Spa(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        self._graph = PoseGraph(
            Pose(
                params.get_float("x0"),
                params.get_float("y0"),
                math.radians(params.get_float("theta_deg")),
            ),
            pose_information(params.get_float("sigma_xy"), params.get_float("sigma_theta")),
            pose_information(
                params.get_float("loop_sigma_xy"), params.get_float("loop_sigma_theta")
            ),
        )
        self._options = Options(
            method="lm" if params.get_string("method") == "lm" else "gn",
            max_iterations=params.get_int("max_iterations"),
            step_tolerance=params.get_float("step_tolerance"),
            lambda_init=params.get_float("lambda_init"),
        )

    @property
    def name(self) -> str:
        return "spa"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LOOP_CLOSURES}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        self._graph.add_step(step, recorder)

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        result = optimize(self._graph.variables(), self._graph.residuals, self._options)
        if recorder is not None:
            self._graph.emit_iterates(result.history, recorder)
        return EstimateResult(poses=tuple(to_pose(value) for value in result.state))
