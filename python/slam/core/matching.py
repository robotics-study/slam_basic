"""Pairs of binary descriptors that show the same point, found by the Hamming distance.

`nearest` compares every query with every train descriptor. `match` keeps the pairs that
pass three tests: an upper bound on the distance, the ratio to the second nearest
descriptor (Lowe, IJCV 60(2), 2004), and mutual agreement of both directions. All
comparisons are made on integers, so every language returns the same pairs. C++ mirror:
core/matching.hpp.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from .types import DESCRIPTOR_BITS, Descriptor

# Larger than every distance: stands for "there is no second descriptor".
NO_NEIGHBOR = DESCRIPTOR_BITS + 1


@dataclass(frozen=True)
class Match:
    query: int  # index in the query list
    train: int  # index of the nearest train descriptor
    distance: int  # differing bits between the two
    second: int  # distance to the second nearest train descriptor, NO_NEIGHBOR for none


def packed(descriptor: Descriptor) -> int:
    """The 256 bits as one integer: a single xor then compares two descriptors."""
    value = 0
    for word in reversed(descriptor):
        value = (value << 32) | word
    return value


def nearest(query: Sequence[Descriptor], train: Sequence[Descriptor]) -> list[Match]:
    """For every query descriptor the nearest train descriptor; the first one on a tie.
    Empty when `train` is empty."""
    if not train:
        return []
    others = [packed(d) for d in train]
    found: list[Match] = []
    for i, d in enumerate(query):
        q = packed(d)
        best, distance, second = 0, NO_NEIGHBOR, NO_NEIGHBOR
        for j, t in enumerate(others):
            h = (q ^ t).bit_count()
            if h < distance:
                best, distance, second = j, h, distance
            elif h < second:
                second = h
        found.append(Match(i, best, distance, second))
    return found


def match(
    query: Sequence[Descriptor],
    train: Sequence[Descriptor],
    max_distance: int = 64,
    ratio: float = 0.8,
    mutual: bool = True,
) -> list[Match]:
    """The nearest neighbors with distance <= max_distance and distance < ratio * second,
    in the order of the queries. `mutual` also requires that the query is the nearest
    neighbor of its train descriptor. ratio > 1 switches the ratio test off."""
    found = nearest(query, train)
    back = nearest(train, query) if mutual else []
    return [
        m
        for m in found
        if m.distance <= max_distance
        and (ratio > 1.0 or float(m.distance) < ratio * float(m.second))
        and (not mutual or back[m.train].train == m.query)
    ]
