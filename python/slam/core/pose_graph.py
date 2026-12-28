"""The pose graph a back end optimizes: one node per step, one edge per relative pose.

Shared by the pose-graph estimators. It turns the step stream into
variables and residuals and does not choose how to minimize them. The initial guess of
each node is dead reckoning, i.e. the odometry composed from the known start pose.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence

from .factors import between_residual, pose_variable, to_pose
from .geometry import pose_compose
from .least_squares import Iteration, Matrix, Options, Residual, Variable, optimize
from .trace import TraceRecorder
from .types import Pose, Step, Twist

# loop_weights(k, chi2 of the loop closures) -> one weight per loop closure.
LoopWeightFn = Callable[[int, list[float]], list[float]]


class PoseGraph:
    def __init__(self, start: Pose, odometry: Matrix, loop: Matrix) -> None:
        self._start = start
        self._odometry = odometry
        self._loop = loop
        self.poses: list[Pose] = []
        self.residuals: list[Residual] = []
        self.loops: list[int] = []  # positions of the loop closures in `residuals`

    def add_step(self, step: Step, recorder: TraceRecorder | None) -> None:
        """Node t, the odometry edge (t-1, t) and the loop closures that arrived at t."""
        if not self.poses:
            pose = self._start
        else:
            assert step.odom is not None  # contract: t >= 1 always carries the command
            pose = pose_compose(self.poses[-1], step.odom)
        self.poses.append(pose)
        if recorder is not None:
            recorder.pose_estimated(step.t, pose)
        if step.odom is not None:
            self.add_edge(step.t - 1, step.t, step.odom, recorder)
        for closure in step.loops or ():
            self.add_loop(closure.i, step.t, closure.d, recorder)

    def add_edge(self, i: int, j: int, d: Twist, recorder: TraceRecorder | None) -> None:
        """A relative pose the back end trusts: odometry, or a scan matched to its submap."""
        self.residuals.append(between_residual(i, j, d, self._odometry))
        if recorder is not None:
            recorder.constraint_added(i, j, d)

    def add_loop(self, i: int, j: int, d: Twist, recorder: TraceRecorder | None) -> None:
        self.loops.append(len(self.residuals))
        self.residuals.append(between_residual(i, j, d, self._loop))
        if recorder is not None:
            recorder.constraint_added(i, j, d, True)

    def variables(self) -> list[Variable]:
        """The nodes, the first one fixed: the edges alone leave the gauge free."""
        return [pose_variable(pose, fixed=k == 0) for k, pose in enumerate(self.poses)]

    def solve_weighted(
        self, options: Options, loop_weights: LoopWeightFn, recorder: TraceRecorder | None
    ) -> list[Pose]:
        """Iteratively reweighted least squares. Only the loop closures are reweighted,
        because the other edges contain no outliers."""

        def weights(k: int, chi2: list[float]) -> list[float]:
            out = [1.0] * len(chi2)
            of_loops = loop_weights(k, [chi2[i] for i in self.loops])
            for index, w in zip(self.loops, of_loops, strict=True):
                out[index] = w
            return out

        result = optimize(self.variables(), self.residuals, options, weights)
        if recorder is not None:
            self.emit_iterates(
                result.history, recorder, lambda it: [it.weights[k] for k in self.loops]
            )
        return [to_pose(value) for value in result.state]

    def emit_iterates(
        self,
        history: Sequence[Iteration],
        recorder: TraceRecorder,
        loop_weights: Callable[[Iteration], list[float]] | None = None,
    ) -> None:
        """One trajectory per iterate, the initial guess first. Rejected trial steps leave
        the state unchanged and are not repeated. `loop_weights` reads the weight of every
        loop closure from an iterate; a back end that never changes them gives none."""
        n = len(self.poses)
        for iteration in history:
            if iteration.accepted:
                recorder.trajectory_found(
                    [to_pose(value) for value in iteration.state[:n]],
                    None if loop_weights is None else loop_weights(iteration),
                )
