"""splitmix64 — the cross-language bit-identical PRNG (spec/data_formats.md).

Every random number in this repository comes from here. The state starts at the
seed and each draw advances it with splitmix64; integers are uint64 (mod 2**64,
overflow included) so Python ints and C++ uint64_t compute identical bits, floats
are float64/double throughout.

    next():  x += 0x9E3779B97F4A7C15            # mod 2^64
             z = x
             z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9
             z = (z ^ (z >> 27)) * 0x94D049BB133111EB
             return z ^ (z >> 31)

    uniform01(): float(next() >> 11) * 2**-53     # exactly 53 bits, [0, 1)
    gaussian(mu, sigma): u1 = uniform01(); u2 = uniform01()   # TWO draws, fixed
                         mu + sigma * sqrt(-2 ln(1 - u1)) * cos(2 pi u2)

Box-Muller keeps only the `cos` branch (the sin branch is discarded): two draws per
gaussian, no cached spare — so the draw COUNT per gaussian is fixed and language-
independent. 1 - u1 never underflows because u1 < 1 always.
"""

from __future__ import annotations

import math
from enum import IntEnum
from typing import TypeVar

import numpy as np
from numpy.typing import NDArray

_T = TypeVar("_T")

_MASK = 0xFFFFFFFFFFFFFFFF
_INCREMENT = 0x9E3779B97F4A7C15


class Stream(IntEnum):
    """Substream numbers of the scenario seed (spec table). Observation and odometry
    noise live on the main stream; every input added later owns a substream, so
    changing its settings leaves the noise of the others untouched."""

    LOOP_TRUE = 1
    LOOP_ALIAS = 2
    LOOP_RANDOM = 3
    WORLD = 4
    DESCRIPTOR = 5
    CAMERA = 6
    IMU = 7
    LIDAR = 8
    ESTIMATOR = 9


class Rng:
    """splitmix64 stream seeded at `seed` (the scenario seed, or an algorithm's own
    declared seed parameter — see spec/data_formats.md draw-order contract)."""

    def __init__(self, seed: int) -> None:
        self._x = seed & _MASK

    def next_u64(self) -> int:
        """One splitmix64 draw as a uint64 value (the raw 64-bit integer)."""
        x = (self._x + _INCREMENT) & _MASK
        self._x = x
        z = x
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & _MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & _MASK
        return z ^ (z >> 31)

    def uniform01(self) -> float:
        """Uniform in [0, 1): the top 53 bits of one draw scaled by 2**-53."""
        return float(self.next_u64() >> 11) * 2.0**-53

    def gaussian(self, mu: float = 0.0, sigma: float = 1.0) -> float:
        """Box-Muller (cos branch only), exactly two uniform draws."""
        u1 = self.uniform01()
        u2 = self.uniform01()
        return mu + sigma * math.sqrt(-2.0 * math.log(1.0 - u1)) * math.cos(2.0 * math.pi * u2)

    def words(self, n: int) -> NDArray[np.uint64]:
        """next_u64() n times, without the cost of a Python loop over the integers."""
        # The state after k draws is x + k * increment, so all states are known at once.
        # uint64 arrays wrap like the C++ integers do.
        k = np.arange(1, n + 1, dtype=np.uint64)
        z = np.uint64(self._x) + k * np.uint64(_INCREMENT)
        self._x = (self._x + n * _INCREMENT) & _MASK
        z = (z ^ (z >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
        z = (z ^ (z >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
        return z ^ (z >> np.uint64(31))

    def gaussians(self, n: int, sigma: float) -> NDArray[np.float64]:
        """gaussian(0, sigma) n times: the same bits and the same draws."""
        u = (self.words(2 * n) >> np.uint64(11)).astype(np.float64) * 2.0**-53
        # numpy's own log and cos may round differently from libm.
        logs = np.array([math.log(v) for v in (1.0 - u[0::2]).tolist()])
        cosines = np.array([math.cos(v) for v in (2.0 * math.pi * u[1::2]).tolist()])
        return 0.0 + sigma * np.sqrt(-2.0 * logs) * cosines

    def bernoulli(self, p: float) -> bool:
        """True with probability p. A certain outcome consumes NO draw: that is what
        keeps a scenario bit-identical when a feature is switched off."""
        if p >= 1.0:
            return True
        if p <= 0.0:
            return False
        return self.uniform01() < p

    def below(self, n: int) -> int:
        """Uniform integer in 0 .. n-1 (one draw)."""
        return int(self.uniform01() * float(n))

    def shuffle(self, items: list[_T]) -> None:
        """Fisher-Yates in place: one draw per item but the first, from the back."""
        for k in range(len(items) - 1, 0, -1):
            j = self.below(k + 1)
            items[k], items[j] = items[j], items[k]

    def poisson(self, lam: float) -> int:
        """Poisson count as the number of unit-rate exponential arrivals within lam
        (count + 1 draws; none when lam <= 0). Uses log only, no exp, because log is
        already part of the cross-language libm contract."""
        if lam <= 0.0:
            return 0
        n = 0
        arrival = -math.log(1.0 - self.uniform01())
        while arrival <= lam:
            n += 1
            arrival += -math.log(1.0 - self.uniform01())
        return n


def substream(seed: int, k: Stream) -> Rng:
    """The k-th independent stream of a scenario seed. The seed is scrambled before k is
    mixed in, so neighboring seeds do not share substreams."""
    return Rng(Rng(Rng(seed).next_u64() ^ int(k)).next_u64())
