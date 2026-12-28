"""RANSAC: fitting a model to data that contain outliers.

Draws minimal samples, fits a model to each and keeps the one that the most data agree
with (Fischler & Bolles, CACM 24(6), 1981). The number of samples follows from the
largest consensus set found so far (Hartley & Zisserman, Multiple View Geometry, 2nd ed.,
Sec. 4.7). Nothing here knows what a model is. C++ mirror: core/ransac.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import Generic, TypeVar

from .rng import Rng

M = TypeVar("M")


@dataclass(frozen=True)
class Trial:
    sample: tuple[int, ...]
    support: int  # size of the consensus set of the best model from this sample, -1: none
    best: int  # largest support so far
    needed: int  # samples required for the confidence, given `best`


@dataclass(frozen=True)
class RansacResult(Generic[M]):
    model: M
    inliers: tuple[int, ...]
    trials: tuple[Trial, ...]


def required_samples(
    inlier_ratio: float, sample_size: int, confidence: float, limit: int
) -> int:
    """Smallest N with 1 - (1 - w^s)^N >= confidence, at most `limit`."""
    good = 1.0
    for _ in range(sample_size):
        good *= inlier_ratio
    if good >= 1.0:
        return 1
    miss = math.log(1.0 - good)
    if miss == 0.0:
        return limit
    n = math.log(1.0 - confidence) / miss
    return limit if n >= limit else max(1, math.ceil(n))


def ransac(
    count: int,
    sample_size: int,
    fit: Callable[[tuple[int, ...]], list[M]],
    error: Callable[[M, int], float],
    threshold: float,
    rng: Rng,
    confidence: float = 0.99,
    max_trials: int = 1000,
) -> RansacResult[M] | None:
    """`fit` returns the models through a sample: none when it is degenerate, several when
    the minimal problem has several solutions. `error` is a nonnegative distance, and a
    datum is an inlier when it is at most `threshold`. The first model with the largest
    support wins. None when no sample gave a model with sample_size inliers."""
    if not 0.0 < confidence < 1.0 or max_trials < 1:
        raise ValueError("ransac: 0 < confidence < 1 and max_trials >= 1 required")
    if count < sample_size:
        return None
    # Partial Fisher-Yates: exactly sample_size draws per trial, without repetition. The
    # order left by one trial is as good a start for the next as any other.
    order = list(range(count))
    found: tuple[M, tuple[int, ...]] | None = None
    trials: list[Trial] = []
    best, needed = sample_size - 1, max_trials
    while len(trials) < needed:
        for k in range(sample_size):
            j = k + rng.below(count - k)
            order[k], order[j] = order[j], order[k]
        sample = tuple(order[:sample_size])
        support = -1
        for model in fit(sample):
            inliers = tuple(i for i in range(count) if error(model, i) <= threshold)
            support = max(support, len(inliers))
            if len(inliers) > best:
                best = len(inliers)
                found = (model, inliers)
                needed = required_samples(best / count, sample_size, confidence, max_trials)
        trials.append(Trial(sample, support, best if found else 0, needed))
    return None if found is None else RansacResult(found[0], found[1], tuple(trials))
