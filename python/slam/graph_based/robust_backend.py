"""robust_backend — pose graph optimization that survives wrong loop closures.

The graph and the solver are those of Sparse Pose Adjustment. What changes is the treatment of
the loop closures; odometry keeps the quadratic loss, because it contains no outliers.

    quadratic    no protection (the baseline)
    huber        M-estimator with a convex loss
    cauchy       M-estimator with a redescending influence function
    switchable   switchable constraints (Suenderhauf & Protzel, IROS 2012)
    dcs          dynamic covariance scaling (Agarwal et al., ICRA 2013)
    max_mixture  max-mixture with a null hypothesis (Olson & Agarwal, IJRR 2013)
    gnc          truncated least squares by graduated non-convexity (Yang et al., RA-L 2020)
    pcm          pairwise consistent measurement set maximization (Mangelson et al., 2018)
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import replace

from ..core.estimator import Capability, Estimator
from ..core.factors import (
    between_error,
    between_jacobians,
    diagonal,
    pose_information,
    to_pose,
)
from ..core.least_squares import (
    Iteration,
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    WeightFn,
    optimize,
)
from ..core.params import ParamSet
from ..core.pose_graph import PoseGraph
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Step, Twist
from .pairwise_consistency import Loop, Odometry, consistent_set
from .robust_loss import (
    GraduatedNonConvexity,
    cauchy,
    dynamic_covariance_scaling,
    huber,
    max_mixture,
)

# loop_weights(k, chi2 of the loop closures) -> one weight per loop closure.
LoopWeightFn = Callable[[int, list[float]], list[float]]


class RobustBackend(Estimator):
    def __init__(self, params: ParamSet) -> None:
        super().__init__(params)
        sigma_xy = params.get_float("sigma_xy")
        sigma_theta = params.get_float("sigma_theta")
        loop_sigma_xy = params.get_float("loop_sigma_xy")
        loop_sigma_theta = params.get_float("loop_sigma_theta")
        self._graph = PoseGraph(
            Pose(
                params.get_float("x0"),
                params.get_float("y0"),
                math.radians(params.get_float("theta_deg")),
            ),
            pose_information(sigma_xy, sigma_theta),
            pose_information(loop_sigma_xy, loop_sigma_theta),
        )
        self._odometry_covariance = _covariance(sigma_xy, sigma_theta)
        self._loop_information = pose_information(loop_sigma_xy, loop_sigma_theta)
        self._loop_covariance = _covariance(loop_sigma_xy, loop_sigma_theta)
        self._loss = params.get_string("method")
        self._threshold = params.get_float("threshold")
        self._null_weight = params.get_float("null_weight")
        self._null_scale = params.get_float("null_scale")
        self._options = Options(
            method="gn",
            max_iterations=params.get_int("max_iterations"),
            step_tolerance=params.get_float("step_tolerance"),
        )
        self._odometry: list[Twist] = []
        self._loops: list[Loop] = []

    @property
    def name(self) -> str:
        return "robust_backend"

    def required_capabilities(self) -> set[Capability]:
        return {Capability.LOOP_CLOSURES}

    def update(self, step: Step, recorder: TraceRecorder | None) -> None:
        self._graph.add_step(step, recorder)
        if step.odom is not None:
            self._odometry.append(step.odom)
        self._loops += [Loop(closure.i, step.t, closure.d) for closure in step.loops or ()]

    def finalize(self, recorder: TraceRecorder | None) -> EstimateResult:
        if self._loss == "switchable":
            return self._solve_switchable(recorder)
        result = optimize(
            self._graph.variables(),
            self._graph.residuals,
            self._options,
            self._on_loops(self._loop_weights()),
        )
        if recorder is not None:
            self._graph.emit_iterates(
                result.history, recorder, lambda it: [it.weights[k] for k in self._graph.loops]
            )
        return EstimateResult(poses=tuple(to_pose(value) for value in result.state))

    def _loop_weights(self) -> LoopWeightFn:
        threshold = self._threshold
        if self._loss == "huber":
            return _per_loop(lambda c: huber(c, threshold))
        if self._loss == "cauchy":
            return _per_loop(lambda c: cauchy(c, threshold))
        if self._loss == "dcs":
            return _per_loop(lambda c: dynamic_covariance_scaling(c, threshold))
        if self._loss == "max_mixture":
            return _per_loop(lambda c: max_mixture(c, self._null_weight, self._null_scale))
        if self._loss == "gnc":
            return GraduatedNonConvexity(threshold).weights
        if self._loss == "pcm":
            kept = consistent_set(
                self._loops,
                Odometry(self._odometry, self._odometry_covariance),
                self._loop_covariance,
                threshold,
            )
            fixed = [1.0 if k in kept else 0.0 for k in range(len(self._loops))]
            return lambda _k, _chi2: fixed
        return _per_loop(lambda _c: 1.0)

    def _on_loops(self, loop_weights: LoopWeightFn) -> WeightFn:
        """Weights of all residuals: 1 for odometry, `loop_weights` for loop closures."""
        loops = self._graph.loops

        def weights(k: int, chi2: list[float]) -> list[float]:
            out = [1.0] * len(chi2)
            for index, w in zip(loops, loop_weights(k, [chi2[i] for i in loops]), strict=True):
                out[index] = w
            return out

        return weights

    def _solve_switchable(self, recorder: TraceRecorder | None) -> EstimateResult:
        """One switch variable s per loop closure: its error is scaled by s, and a prior
        (1 - s)^2 threshold pulls s towards 1."""
        n = len(self._graph.poses)
        variables = self._graph.variables()
        residuals = list(self._graph.residuals)
        for slot, (index, loop) in enumerate(zip(self._graph.loops, self._loops, strict=True)):
            variables.append(Variable([1.0], 1, _retract_switch))
            residuals[index] = _switched_residual(loop, n + slot, self._loop_information)
            residuals.append(_switch_prior(n + slot, self._threshold))
        # A switch touches one loop closure only, so eliminating the switches first adds
        # no fill-in beyond the edges the graph already has.
        switches_first = [*range(n, len(variables)), *range(1, n)]
        result = optimize(variables, residuals, replace(self._options, order=switches_first))

        def squared_switches(iteration: Iteration) -> list[float]:
            return [value[0] * value[0] for value in iteration.state[n:]]

        if recorder is not None:
            self._graph.emit_iterates(result.history, recorder, squared_switches)
        return EstimateResult(poses=tuple(to_pose(value) for value in result.state[:n]))


def _covariance(sigma_xy: float, sigma_theta: float) -> Matrix:
    return diagonal(sigma_xy * sigma_xy, sigma_xy * sigma_xy, sigma_theta * sigma_theta)


def _per_loop(weight: Callable[[float], float]) -> LoopWeightFn:
    return lambda _k, chi2: [weight(c) for c in chi2]


def _retract_switch(value: Vector, delta: Vector) -> Vector:
    return [min(1.0, max(0.0, value[0] + delta[0]))]


def _switched_residual(loop: Loop, switch: int, information: Matrix) -> Residual:
    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        e = between_error(x[0], x[1], loop.d)
        s = x[2][0]
        blocks = between_jacobians(x[0], x[1])
        scaled = [[[s * v for v in row] for row in block] for block in blocks]
        return [s * v for v in e], [*scaled, [[v] for v in e]]

    return Residual((loop.i, loop.j, switch), information, evaluate)


def _switch_prior(switch: int, information: float) -> Residual:
    return Residual((switch,), [[information]], lambda x: ([1.0 - x[0][0]], [[[-1.0]]]))
