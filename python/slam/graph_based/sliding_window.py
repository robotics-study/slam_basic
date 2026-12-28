"""Fixed-lag smoothing: the poses of the last steps and the landmarks, older poses marginalized.

A window of poses is optimized after every step. When it exceeds its size, the oldest pose
leaves. `marginalize` replaces all residuals of that pose by one linear residual on its
neighbors, the prior, which holds exactly the information that they had at the current
linearization (Sibley, Matthies & Sukhatme, JFR 2010). The prior cannot be linearized again.
If the variables it contains are linearized at newer estimates in the remaining residuals,
the two parts of the information matrix belong to different points, and the sum fixes the
heading of the whole map although no measurement does. Keeping the first linearization point
of every variable in the prior avoids this (Huang, Mourikis & Roumeliotis, ISER 2008).

C++ mirror: graph_based/sliding_window.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Literal

from ..core.factors import (
    bearing_range_residual,
    between_residual,
    point_variable,
    pose_variable,
    prior_residual,
    to_pose,
)
from ..core.geometry import pose_compose, robot_to_world, wrap
from ..core.least_squares import (
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    build_system,
    cholesky,
    factorize,
    householder_qr,
    optimize,
)
from ..core.types import Point, Pose, Step

# What happens to the oldest pose when it leaves the window.
#   fixed            its measurements are dropped and the next pose is held at its estimate
#   marginalized     prior, all other residuals linearized at the current estimate
#   first_estimates  prior, variables in the prior keep their first linearization point
Strategy = Literal["fixed", "marginalized", "first_estimates"]


@dataclass(frozen=True)
class Settings:
    window: int  # number of poses that are kept, at least 2
    strategy: Strategy
    start: Pose
    prior: Matrix  # information of the start pose
    motion: Matrix  # information of one odometry measurement
    sensor: Matrix  # information of one (range, bearing) observation
    max_iterations: int = 20
    step_tolerance: float = 1e-6

    def __post_init__(self) -> None:
        if self.window < 2:
            raise ValueError("sliding window: a window has at least 2 poses")


@dataclass(frozen=True)
class Frame:
    """The estimate after one step."""

    poses: list[Pose]  # the window, oldest first
    landmarks: dict[int, Point]
    covariance: Matrix  # of the newest pose
    iterations: int


@dataclass(frozen=True)
class Prior:
    """|e + A (x - x0)|^2 on the variables `keys`, stacked in this order."""

    keys: tuple[int, ...]
    a: Matrix
    e: Vector
    at: list[Vector]


def difference(value: Vector, origin: Vector) -> Vector:
    """The increment that takes `origin` to `value`; the third entry of a pose is an angle."""
    out = [value[k] - origin[k] for k in range(len(value))]
    if len(out) == 3:
        out[2] = wrap(out[2])
    return out


def prior_as_residual(prior: Prior) -> Residual:
    rows = len(prior.a)

    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        delta = [d for value, at in zip(x, prior.at, strict=True) for d in difference(value, at)]
        error = []
        for r in range(rows):
            s = prior.e[r]
            for c in range(len(delta)):
                s += prior.a[r][c] * delta[c]
            error.append(s)
        jacobians, start = [], 0
        for value in x:
            jacobians.append([row[start : start + len(value)] for row in prior.a])
            start += len(value)
        return error, jacobians

    identity = [[1.0 if r == c else 0.0 for c in range(rows)] for r in range(rows)]
    return Residual(prior.keys, identity, evaluate)


def marginalize(residuals: list[Residual], state: list[Vector], gone: int) -> Prior:
    """One linear residual that stands for `residuals`, all of which contain variable `gone`.

    The rows are whitened, stacked with the columns of `gone` first and reduced by QR. The
    rows below those of `gone` do not contain it. They are the prior."""
    others = sorted({k for res in residuals for k in res.keys if k != gone})
    offset: dict[int, int] = {}
    size = 0
    for v in [gone, *others]:
        offset[v] = size
        size += len(state[v])
    a: Matrix = []
    b: Vector = []
    for res in residuals:
        e, jacobians = res.evaluate([state[k] for k in res.keys])
        low = cholesky(res.information)
        if low is None:
            raise ValueError("sliding window: the information of a residual is singular")
        n = len(e)
        # Omega = L L^T, so the whitened rows are L^T J and L^T e.
        for r in range(n):
            row = [0.0] * size
            for key, jacobian in zip(res.keys, jacobians, strict=True):
                for c in range(len(state[key])):
                    s = 0.0
                    for m in range(r, n):
                        s += low[m][r] * jacobian[m][c]
                    row[offset[key] + c] = s
            s = 0.0
            for m in range(r, n):
                s += low[m][r] * e[m]
            a.append(row)
            b.append(s)
    # The reflections need at least as many rows as columns. Zero rows say nothing.
    while len(a) < size:
        a.append([0.0] * size)
        b.append(0.0)
    upper, qtb = householder_qr(a, b)
    first = len(state[gone])
    return Prior(
        tuple(others),
        [row[first:] for row in upper[first:]],
        qtb[first:size],
        [state[v][:] for v in others],
    )


def held(residual: Residual, points: list[Vector | None]) -> Residual:
    """The same error with the Jacobians evaluated at `points` where one is given."""

    def evaluate(x: list[Vector]) -> tuple[Vector, list[Matrix]]:
        error, _ = residual.evaluate(x)
        at = [value if p is None else p for value, p in zip(x, points, strict=True)]
        return error, residual.evaluate(at)[1]

    return replace(residual, evaluate=evaluate)


@dataclass
class SlidingWindow:
    """Variables are numbered in the order of appearance and keep their number."""

    settings: Settings
    values: list[Vector] = field(default_factory=list)
    window: list[int] = field(default_factory=list)  # variable numbers of the poses
    slots: dict[int, int] = field(default_factory=dict)  # landmark id -> variable number
    residuals: list[Residual] = field(default_factory=list)
    points: dict[int, Vector] = field(default_factory=dict)  # frozen linearization points
    anchor: int | None = None  # pose that is held fixed

    def update(self, step: Step) -> Frame:
        s = self.settings
        number = len(self.values)
        if step.odom is None:
            pose = s.start
            self.residuals.append(prior_residual(number, pose, s.prior))
        else:
            last = self.window[-1]
            pose = pose_compose(to_pose(self.values[last]), step.odom)
            self.residuals.append(between_residual(last, number, step.odom, s.motion))
        self.values.append([pose.x, pose.y, pose.theta])
        self.window.append(number)
        for z in step.obs or ():
            if z.id not in self.slots:
                self.slots[z.id] = len(self.values)
                local = (z.range * math.cos(z.bearing), z.range * math.sin(z.bearing))
                self.values.append([*robot_to_world(local, pose)])
            slot = self.slots[z.id]
            self.residuals.append(
                bearing_range_residual(number, slot, z.range, z.bearing, s.sensor)
            )
        if len(self.window) > s.window:
            self._drop_oldest()
        return self._solve()

    def linearized(self) -> list[Residual]:
        """The residuals with the linearization points that the strategy prescribes."""
        if not self.points:
            return self.residuals
        return [held(r, [self.points.get(k) for k in r.keys]) for r in self.residuals]

    def _drop_oldest(self) -> None:
        gone = self.window.pop(0)
        touching = [r for r in self.linearized() if gone in r.keys]
        self.residuals = [r for r in self.residuals if gone not in r.keys]
        if self.settings.strategy == "fixed":
            self.anchor = self.window[0]
            seen = {k for r in self.residuals for k in r.keys}
            self.slots = {i: v for i, v in self.slots.items() if v in seen}
            return
        prior = marginalize(touching, self.values, gone)
        self.residuals.append(prior_as_residual(prior))
        if self.settings.strategy == "first_estimates":
            self.points.pop(gone, None)
            for key, value in zip(prior.keys, prior.at, strict=True):
                self.points.setdefault(key, value)

    def _solve(self) -> Frame:
        free = [*self.window, *self.slots.values()]
        number = {v: k for k, v in enumerate(free)}
        variables: list[Variable] = [
            pose_variable(to_pose(self.values[v]), v == self.anchor) for v in self.window
        ]
        variables += [point_variable(*self.values[v]) for v in self.slots.values()]
        residuals = [
            replace(r, keys=tuple(number[k] for k in r.keys)) for r in self.linearized()
        ]
        options = Options(
            method="gn",
            max_iterations=self.settings.max_iterations,
            step_tolerance=self.settings.step_tolerance,
        )
        result = optimize(variables, residuals, options)
        for v, value in zip(free, result.state, strict=True):
            self.values[v] = value
        factor = factorize(build_system(variables, residuals, result.state))
        if factor is None:
            raise ValueError("sliding window: the measurements do not determine the window")
        newest = len(self.window) - 1
        return Frame(
            [to_pose(self.values[v]) for v in self.window],
            {i: (self.values[v][0], self.values[v][1]) for i, v in self.slots.items()},
            factor.covariance(newest, newest),
            len(result.history) - 1,
        )
