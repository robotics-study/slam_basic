"""FAB-MAP: the probability that two images show the same place (Cummins & Newman, IJRR
27(6), 2008).

An image is the set of its visual words. Words that belong to the same object appear
together, so they are not independent evidence. Their joint distribution is approximated by
the tree of pairwise dependences with the largest total mutual information (Chow & Liu, IEEE
Trans. Inf. Theory 14(3), 1968), learned from training images. A place that is not in the map
is represented by the training images. Simplification: every image is a place of its own,
seen once. C++ mirror: slam/place_recognition/fab_map.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

# Two values of the mutual information that differ by less are equal up to rounding.
_TIE = 1e-12
# Bounds of the probability that a word exists at a place, before anything was seen there.
_RARE = 1e-3


@dataclass(frozen=True)
class DependenceTree:
    """p(z_1 ... z_n) = product of p(z_q | z_parent(q)); the root has parent -1."""

    parent: tuple[int, ...]
    marginal: tuple[float, ...]  # p(z_q = 1)
    given: tuple[tuple[float, float], ...]  # p(z_q = 1 | z_parent = 0), (... = 1)


def mutual_information(n11: int, n10: int, n01: int, n00: int) -> float:
    """Of two binary variables, in nats, from the counts of their four combinations."""
    n = float(n11 + n10 + n01 + n00)
    total = 0.0
    for joint, a, b in (
        (n11, n11 + n10, n11 + n01),
        (n10, n11 + n10, n10 + n00),
        (n01, n01 + n00, n11 + n01),
        (n00, n01 + n00, n10 + n00),
    ):
        if joint > 0:
            total += float(joint) / n * math.log(float(joint) * n / (float(a) * float(b)))
    return total


def _occurrences(images: Sequence[Sequence[int]], size: int) -> NDArray[np.int64]:
    seen = np.zeros((len(images), size), dtype=np.int64)
    for i, words in enumerate(images):
        seen[i, list(set(words))] = 1
    return seen


def _estimated(
    images: Sequence[Sequence[int]], size: int
) -> tuple[list[list[int]], list[int], list[float]]:
    """Joint counts, counts, and marginals with one added success and failure, which keeps
    them away from 0 and 1."""
    seen = _occurrences(images, size)
    counts = [int(c) for c in seen.sum(axis=0)]
    marginal = [(float(c) + 1.0) / (float(len(images)) + 2.0) for c in counts]
    return (seen.T @ seen).tolist(), counts, marginal


def independent_words(images: Sequence[Sequence[int]], size: int) -> DependenceTree:
    """No dependences at all (naive Bayes), for comparison."""
    marginal = _estimated(images, size)[2]
    return DependenceTree((-1,) * size, tuple(marginal), tuple((m, m) for m in marginal))


def chow_liu(images: Sequence[Sequence[int]], size: int) -> DependenceTree:
    """The maximum spanning tree of the mutual information, grown from word 0 (Prim). A
    conditional is the observed frequency, with the marginal counted as one observation."""
    n = len(images)
    both, counts, marginal = _estimated(images, size)

    def information(a: int, b: int) -> float:
        n11 = both[a][b]
        n10, n01 = counts[a] - n11, counts[b] - n11
        return mutual_information(n11, n10, n01, n - n11 - n10 - n01)

    parent = [-1] * size
    link = [information(q, 0) for q in range(size)]
    nearest = [0] * size
    outside = list(range(1, size))
    while outside:
        chosen = outside[0]
        for q in outside:
            if link[q] > link[chosen] + _TIE:
                chosen = q
        parent[chosen] = nearest[chosen]
        outside.remove(chosen)
        for q in outside:
            value = information(q, chosen)
            if value > link[q] + _TIE:
                link[q], nearest[q] = value, chosen
    given: list[tuple[float, float]] = []
    for q, p in enumerate(parent):
        if p < 0:
            given.append((marginal[q], marginal[q]))
            continue
        together = both[q][p]
        given.append(
            (
                (float(counts[q] - together) + marginal[q]) / (float(n - counts[p]) + 1.0),
                (float(together) + marginal[q]) / (float(counts[p]) + 1.0),
            )
        )
    return DependenceTree(tuple(parent), tuple(marginal), tuple(given))


@dataclass(frozen=True)
class Detector:
    """How reliably a word that exists at a place appears in its image."""

    seen: float = 0.8  # p(z = 1 | e = 1)
    false: float = 0.07  # p(z = 1 | e = 0)


def word_likelihood(
    z: int,
    z_parent: int,
    z_place: int,
    marginal: float,
    given: tuple[float, float],
    detector: Detector,
) -> float:
    """p(z_q = z | z_parent, L) for a place L whose image had z_q = z_place. Sums over
    e_q, the existence of the word there; e_q and z_parent are independent given z_q."""
    exists = (marginal - detector.false) / (detector.seen - detector.false)
    exists = min(1.0 - _RARE, max(_RARE, exists))
    hit = detector.seen if z_place else 1.0 - detector.seen
    miss = detector.false if z_place else 1.0 - detector.false
    here = hit * exists / (hit * exists + miss * (1.0 - exists))
    conditional = given[z_parent]
    total = 0.0
    for p_z1, p_e in ((detector.seen, here), (detector.false, 1.0 - here)):
        yes = p_z1 * conditional / marginal
        no = (1.0 - p_z1) * (1.0 - conditional) / (1.0 - marginal)
        total += p_e * (yes if z else no) / (yes + no)
    return total


class FabMap:
    """Places are added in the order of the images. `posterior` compares an image with the
    first `count` places and with a place that is not in the map."""

    def __init__(
        self,
        tree: DependenceTree,
        training: Sequence[Sequence[int]],
        detector: Detector,
        p_new: float = 0.9,
    ) -> None:
        self._size = len(tree.parent)
        self._parent = tree.parent
        self._p_new = p_new
        # log p(z_q | z_parent, z_place) for the eight combinations.
        self._table = np.array(
            [
                [
                    [
                        [math.log(word_likelihood(z, zp, zi, m, g, detector)) for zi in (0, 1)]
                        for zp in (0, 1)
                    ]
                    for z in (0, 1)
                ]
                for m, g in zip(tree.marginal, tree.given, strict=True)
            ]
        )
        self._elsewhere = _occurrences(training, self._size)
        self._places = np.zeros((0, self._size), dtype=np.int64)

    def add(self, words: Sequence[int]) -> None:
        self._places = np.vstack([self._places, _occurrences([words], self._size)])

    def _log_likelihood(
        self, z: NDArray[np.int64], places: NDArray[np.int64]
    ) -> NDArray[np.float64]:
        out = np.zeros(len(places))
        for q, p in enumerate(self._parent):
            out += self._table[q, z[q], z[p] if p >= 0 else 0][places[:, q]]
        return out

    def posterior(self, words: Sequence[int], count: int) -> tuple[list[float], float]:
        """(probability of each of the first `count` places, probability of a new place).
        The prior is p_new for a new place and uniform over the others."""
        if count == 0:
            return [], 1.0
        z = _occurrences([words], self._size)[0]
        old = self._log_likelihood(z, self._places[:count]).tolist()
        new = self._log_likelihood(z, self._elsewhere).tolist()
        largest = max(max(old), max(new))
        average = 0.0
        for x in new:
            average += math.exp(x - largest)
        weights = [math.exp(x - largest) * (1.0 - self._p_new) / float(count) for x in old]
        fresh = average / float(len(new)) * self._p_new
        total = fresh
        for w in weights:
            total += w
        return [w / total for w in weights], fresh / total


def strongest_neighborhood(probabilities: Sequence[float], near: int = 3) -> tuple[int, float]:
    """The most probable place and the total probability of the places at most `near` images
    away from it. Neighboring images show the same surroundings and share the probability.
    (-1, 0) without places."""
    if not probabilities:
        return -1, 0.0
    best = probabilities.index(max(probabilities))
    total = 0.0
    for p in probabilities[max(0, best - near) : best + near + 1]:
        total += p
    return best, total
