"""Bags of binary words: an image as a sparse vector of visual words.

A vocabulary tree (Nistér & Stewénius, CVPR 2006) maps a descriptor to a word by greedy
descent. The tree is trained on binary descriptors by k-medians with the seeding of
k-means++, as in Gálvez-López & Tardós (T-RO 28(5), 2012). An image becomes the tf-idf
vector of its words, normalized to sum 1, and an inverted index scores it against all
stored images at once. Distances, medians and seeds use integers only, so every language
builds the same tree. C++ mirror: core/bag_of_words.hpp.

    vocabulary = train_vocabulary(descriptors, branching, depth, rng)
    weights = idf([vocabulary.words(d) for d in training_images], vocabulary.size)
    vector = bow_vector(vocabulary.words(image), weights)
    index = InvertedIndex(vocabulary.size);  index.add(vector);  index.scores(vector)
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .matching import packed
from .rng import Rng
from .types import DESCRIPTOR_BITS, Descriptor

# (word, weight) with ascending word; the weights are positive and sum to 1.
BowVector = tuple[tuple[int, float], ...]

# The medians usually settle in fewer rounds. The bound keeps the training time linear.
_MAX_ROUNDS = 12


@dataclass(frozen=True)
class Node:
    center: Descriptor
    children: tuple[int, ...]  # indices of nodes; empty for a word
    word: int  # -1 for an inner node


@dataclass(frozen=True)
class Vocabulary:
    nodes: tuple[Node, ...]  # nodes[0] is the root, whose center is not used
    size: int  # number of words

    def path(self, descriptor: Descriptor) -> list[int]:
        """Nodes from the first level to the word; at each node the nearest child, the
        first one on a tie."""
        d = packed(descriptor)
        out: list[int] = []
        children = self.nodes[0].children
        while children:
            distances = [(d ^ packed(self.nodes[c].center)).bit_count() for c in children]
            out.append(children[distances.index(min(distances))])
            children = self.nodes[out[-1]].children
        return out

    def word(self, descriptor: Descriptor) -> int:
        path = self.path(descriptor)
        return self.nodes[path[-1] if path else 0].word

    def words(self, descriptors: Sequence[Descriptor]) -> list[int]:
        return [self.word(d) for d in descriptors]


def _seeds(items: list[int], k: int, rng: Rng) -> list[int]:
    """k-means++ (Arthur & Vassilvitskii, SODA 2007): every further center is an item drawn
    with probability proportional to its squared distance from the nearest center. Fewer
    than k centers when there are fewer different items."""
    centers = [items[rng.below(len(items))]]
    gap = [(x ^ centers[0]).bit_count() for x in items]
    while len(centers) < k:
        total = sum(g * g for g in gap)
        if total == 0:
            break
        target = rng.uniform01() * float(total)
        reached, chosen = 0, 0
        for i, g in enumerate(gap):
            reached += g * g
            if g > 0:
                chosen = i
            if float(reached) > target:
                break
        centers.append(items[chosen])
        gap = [min(g, (x ^ centers[-1]).bit_count()) for g, x in zip(gap, items, strict=True)]
    return centers


def _assign(items: list[int], centers: list[int]) -> list[int]:
    out: list[int] = []
    for x in items:
        distances = [(x ^ c).bit_count() for c in centers]
        out.append(distances.index(min(distances)))
    return out


def _median(bits: NDArray[np.uint8]) -> int:
    """The bit string with the smallest sum of distances to the rows: the majority of every
    bit, and 0 when both values are equally frequent."""
    ones = bits.sum(axis=0, dtype=np.int64)
    majority = (2 * ones > len(bits)).astype(np.uint8)
    return int.from_bytes(np.packbits(majority, bitorder="little").tobytes(), "little")


def _cluster(
    items: list[int], bits: NDArray[np.uint8], k: int, rng: Rng
) -> tuple[list[int], list[int]]:
    """Centers and the cluster of every item. Empty clusters are left out."""
    centers = _seeds(items, k, rng)
    member = _assign(items, centers)
    for _ in range(_MAX_ROUNDS):
        group = np.array(member)
        for c in range(len(centers)):
            if (group == c).any():
                centers[c] = _median(bits[group == c])
        again = _assign(items, centers)
        if again == member:
            break
        member = again
    used = sorted(set(member))
    return [centers[c] for c in used], [used.index(m) for m in member]


def _unpacked(value: int) -> Descriptor:
    return tuple((value >> (32 * k)) & 0xFFFFFFFF for k in range(DESCRIPTOR_BITS // 32))


def train_vocabulary(
    descriptors: Sequence[Descriptor], branching: int, depth: int, rng: Rng
) -> Vocabulary:
    """A tree with at most branching**depth words. A node is not divided further when its
    descriptors are all equal. Nodes and words are numbered depth first."""
    if branching < 2 or depth < 1 or not descriptors:
        raise ValueError("vocabulary: branching >= 2, depth >= 1 and descriptors required")
    items = [packed(d) for d in descriptors]
    raw = np.frombuffer(
        b"".join(x.to_bytes(DESCRIPTOR_BITS // 8, "little") for x in items), dtype=np.uint8
    )
    bits = np.unpackbits(raw.reshape(len(items), -1), axis=1, bitorder="little")
    nodes: list[Node] = []
    size = 0

    def grow(center: int, members: list[int], level: int) -> int:
        nonlocal size
        at = len(nodes)
        nodes.append(Node(_unpacked(center), (), -1))
        inside = [items[i] for i in members]
        if level == depth or all(x == inside[0] for x in inside):
            nodes[at] = Node(nodes[at].center, (), size)
            size += 1
            return at
        centers, member = _cluster(inside, bits[members], branching, rng)
        children = tuple(
            grow(c, [i for i, m in zip(members, member, strict=True) if m == k], level + 1)
            for k, c in enumerate(centers)
        )
        nodes[at] = Node(nodes[at].center, children, -1)
        return at

    grow(0, list(range(len(items))), 0)
    return Vocabulary(tuple(nodes), size)


def idf(images: Sequence[Sequence[int]], size: int) -> list[float]:
    """ln(N / n) for every word, n of the N images containing it. A word that no image
    contains has weight 0, because its frequency is unknown."""
    counts = [0] * size
    for words in images:
        for w in set(words):
            counts[w] += 1
    n = float(len(images))
    return [math.log(n / float(c)) if c > 0 else 0.0 for c in counts]


def bow_vector(words: Sequence[int], weights: Sequence[float]) -> BowVector:
    """Occurrences of each word times its idf, divided by the sum. Words of weight 0 are
    left out; empty when none remains."""
    counts: dict[int, int] = {}
    for w in words:
        counts[w] = counts.get(w, 0) + 1
    entries = [(w, float(counts[w]) * weights[w]) for w in sorted(counts) if weights[w] > 0.0]
    total = 0.0
    for _, x in entries:
        total += x
    return tuple((w, x / total) for w, x in entries)


def similarity(a: BowVector, b: BowVector) -> float:
    """1 - |a - b|_1 / 2, which is the sum of the smaller weight over the common words."""
    other = dict(b)
    total = 0.0
    for w, x in a:
        total += min(x, other.get(w, 0.0))
    return total


class InvertedIndex:
    """For every word the images that contain it, with the weight there."""

    def __init__(self, size: int) -> None:
        self._postings: list[list[tuple[int, float]]] = [[] for _ in range(size)]
        self.images = 0

    def add(self, vector: BowVector) -> int:
        """Stores the image and returns its number."""
        for w, x in vector:
            self._postings[w].append((self.images, x))
        self.images += 1
        return self.images - 1

    def scores(self, vector: BowVector) -> list[float]:
        """`similarity` to every stored image. Only images that share a word are touched."""
        out = [0.0] * self.images
        for w, x in vector:
            for image, y in self._postings[w]:
                out[image] += min(x, y)
        return out

    def visited(self, vector: BowVector) -> int:
        """Number of stored entries that `scores` reads."""
        return sum(len(self._postings[w]) for w, _ in vector)
