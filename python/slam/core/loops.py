"""Simulated loop closure front end (spec/data_formats.md, "loop closure 제약").

A pose graph back end consumes the constraints a front end found. This module produces
that output directly from ground truth: correct constraints at revisited poses, wrong ones
between places that look the same, and wrong ones between unrelated places. Each kind
draws from its own substream, so raising the share of wrong constraints leaves the correct
ones, the observations and the odometry bit-identical.
"""

from __future__ import annotations

import math

from .geometry import pose_compose, pose_minus, wrap
from .rng import Rng, Stream, substream
from .types import LoopClosure, LoopClosureConfig, PlaceAlias, Pose, Twist

# One simulated constraint with its ground truth (True = correct).
Labeled = tuple[LoopClosure, bool]


def _distance(a: Pose, b: Pose) -> float:
    dx = a.x - b.x
    dy = a.y - b.y
    return math.sqrt(dx * dx + dy * dy)


class LoopClosureSimulator:
    """Yields the loop closures of each step. ``at(j)`` must be called for j = 0, 1, 2, ...
    in order, because every call advances the substreams."""

    def __init__(self, config: LoopClosureConfig, poses: list[Pose], seed: int) -> None:
        self._config = config
        self._poses = poses
        self._rng_true = substream(seed, Stream.LOOP_TRUE)
        self._rng_alias = substream(seed, Stream.LOOP_ALIAS)
        self._rng_random = substream(seed, Stream.LOOP_RANDOM)

    def at(self, j: int) -> tuple[tuple[LoopClosure, ...], tuple[bool, ...]]:
        """(constraints of step j, their correctness), sorted by the past step i."""
        n_past = j - self._config.min_gap + 1  # candidates are i = 0 .. n_past - 1
        found = self._correct(j, n_past) + self._aliased(j, n_past) + self._random(j, n_past)
        found.sort(key=lambda labeled: labeled[0].i)  # stable: equal i keeps the kind order
        return tuple(loop for loop, _ in found), tuple(ok for _, ok in found)

    def _nearest(self, target: Pose, candidates: list[int]) -> int | None:
        """Candidate step nearest to the target position (ties: the smallest index)."""
        best: int | None = None
        best_dist = math.inf
        for i in candidates:
            dist = _distance(self._poses[i], target)
            if dist < best_dist:
                best, best_dist = i, dist
        return best

    def _measure(self, rng: Rng, i: int, target: Pose) -> LoopClosure:
        """The noisy pose of `target` in the frame of step i."""
        d = pose_minus(self._poses[i], target)
        ex = rng.gaussian(0.0, self._config.sigma_xy)
        ey = rng.gaussian(0.0, self._config.sigma_xy)
        etheta = rng.gaussian(0.0, self._config.sigma_theta)
        return LoopClosure(i, Twist(d.dx + ex, d.dy + ey, wrap(d.dtheta + etheta)))

    def _correct(self, j: int, n_past: int) -> list[Labeled]:
        here = self._poses[j]
        i = self._nearest(here, list(range(n_past)))
        if i is None or _distance(self._poses[i], here) > self._config.radius:
            return []
        if not self._rng_true.bernoulli(self._config.p_detect):
            return []
        return [(self._measure(self._rng_true, i, here), True)]

    def _aliased(self, j: int, n_past: int) -> list[Labeled]:
        found: list[Labeled] = []
        for alias in self._config.aliases:
            for origin, twin in ((alias.a, alias.b), (alias.b, alias.a)):
                loop = self._mistake(alias, origin, twin, j, n_past)
                if loop is not None:
                    found.append((loop, False))
        return found

    def _mistake(
        self, alias: PlaceAlias, origin: Pose, twin: Pose, j: int, n_past: int
    ) -> LoopClosure | None:
        """The robot stands near `twin` and takes it for `origin`."""
        here = self._poses[j]
        if _distance(here, twin) > alias.radius:
            return None
        apparent = pose_compose(origin, pose_minus(twin, here))
        near_origin = [
            i for i in range(n_past) if _distance(self._poses[i], origin) <= alias.radius
        ]
        i = self._nearest(apparent, near_origin)
        if i is None or not self._rng_alias.bernoulli(alias.p):
            return None
        return self._measure(self._rng_alias, i, apparent)

    def _random(self, j: int, n_past: int) -> list[Labeled]:
        here = self._poses[j]
        radius = self._config.radius
        elsewhere = [i for i in range(n_past) if _distance(self._poses[i], here) > radius]
        rng = self._rng_random
        if not elsewhere or not rng.bernoulli(self._config.p_false):
            return []
        i = elsewhere[rng.below(len(elsewhere))]
        dx = radius * (2.0 * rng.uniform01() - 1.0)
        dy = radius * (2.0 * rng.uniform01() - 1.0)
        return [(LoopClosure(i, Twist(dx, dy, rng.gaussian(0.0, self._config.sigma_theta))), False)]
