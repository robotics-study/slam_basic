"""Nearest neighbors among 3D points, and thinning of a point cloud.

Mirrors the C++ `core/kdtree.hpp`. A k-d tree (Bentley, CACM 18(9), 1975) halves the
points at the median of the axis along which they spread most. A query descends to the
leaf that contains it and then visits the other side of a split only if the splitting
plane is not farther than the k-th neighbor found so far.

Neighbors are ordered by (squared distance, index). The answer therefore does not depend
on the shape of the tree, and the three languages agree although this one answers many
queries at once with numpy.
"""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

Floats = NDArray[np.float64]
Ints = NDArray[np.int64]

_LEAF = 16
# Voxel coordinates are packed into one integer, 17 bits for each axis.
_VOXEL_OFFSET = 1 << 16
_VOXEL_SPAN = 1 << 17


class NearestPoints(Protocol):
    """A set of points that answers nearest-neighbor queries."""

    @property
    def points(self) -> Floats: ...

    def nearest(
        self, queries: Floats, k: int = 1, radius: float = math.inf
    ) -> tuple[Ints, Floats]: ...


def keep_nearest(
    index: Ints, square: Floats, who: Ints, found_index: Ints, found_square: Floats
) -> None:
    """Merge candidates, one row for every query in `who`, into the neighbors found so far."""
    k = index.shape[1]
    all_square = np.concatenate([square[who], found_square], axis=1)
    all_index = np.concatenate([index[who], found_index], axis=1)
    best = np.lexsort((all_index, all_square), axis=-1)[:, :k]
    square[who] = np.take_along_axis(all_square, best, axis=1)
    index[who] = np.take_along_axis(all_index, best, axis=1)


class KdTree:
    """Static tree over the rows of an (n, 3) array."""

    def __init__(self, points: Floats) -> None:
        self.points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        self._size = len(self.points)
        axis: list[int] = []
        split: list[float] = []
        # Both sides of a split; for a leaf, its row in the leaf arrays.
        children: list[list[int]] = []
        leaves: list[Ints] = []
        self._depth = 0
        # (points of the node, depth, parent, side)
        stack = [(np.arange(self._size), 1, -1, 0)] if self._size else []
        while stack:
            index, depth, parent, side = stack.pop()
            node = len(axis)
            if parent >= 0:
                children[parent][side] = node
            self._depth = max(self._depth, depth)
            children.append([-1, -1])
            if len(index) <= _LEAF:
                axis.append(-1)
                split.append(0.0)
                children[node][0] = len(leaves)
                leaves.append(np.sort(index))
                continue
            own = self.points[index]
            widest = int(np.argmax(own.max(axis=0) - own.min(axis=0)))
            ordered = index[np.argsort(own[:, widest], kind="stable")]
            middle = len(index) // 2
            axis.append(widest)
            split.append(float(self.points[ordered[middle], widest]))
            stack.append((ordered[middle:], depth + 1, node, 1))
            stack.append((ordered[:middle], depth + 1, node, 0))
        self._axis = np.array(axis, dtype=np.int64)
        self._split = np.array(split)
        self._children = np.array(children, dtype=np.int64).reshape(-1, 2)
        # Leaves padded to one length: the padding is infinitely far away.
        self._leaf_index = np.full((len(leaves), _LEAF), self._size, dtype=np.int64)
        self._leaf_points = np.full((len(leaves), _LEAF, 3), math.inf)
        for k, leaf in enumerate(leaves):
            self._leaf_index[k, : len(leaf)] = leaf
            self._leaf_points[k, : len(leaf)] = self.points[leaf]

    def nearest(self, queries: Floats, k: int = 1, radius: float = math.inf) -> tuple[Ints, Floats]:
        """The k nearest points within `radius` (inclusive) of every row of `queries`.

        Returns indices and squared distances of shape (m, k), nearest first. Where fewer
        than k points lie within the radius, the rest is filled with -1 and infinity."""
        queries = np.asarray(queries, dtype=np.float64).reshape(-1, 3)
        m = len(queries)
        index = np.full((m, k), self._size, dtype=np.int64)
        square = np.full((m, k), radius * radius)
        if self._size and m:
            self._search(queries, k, index, square)
        missing = index == self._size
        index[missing] = -1
        square[missing] = math.inf
        return index, square

    def _search(self, queries: Floats, k: int, index: Ints, square: Floats) -> None:
        """All queries walk the tree in lockstep: every round, each one takes the next node
        from its own stack."""
        m = len(queries)
        nodes = np.zeros((m, self._depth + 1), dtype=np.int64)
        gaps = np.zeros((m, self._depth + 1))
        height = np.ones(m, dtype=np.int64)
        active = np.arange(m)
        while len(active):
            height[active] -= 1
            level = height[active]
            node = nodes[active, level]
            near = gaps[active, level] <= square[active, k - 1]
            walking, node = active[near], node[near]
            axis = self._axis[node]
            leaf = axis < 0
            self._scan_leaf(queries, index, square, walking[leaf], self._children[node[leaf], 0])
            walking, node, axis = walking[~leaf], node[~leaf], axis[~leaf]
            gap = queries[walking, axis] - self._split[node]
            low = (gap < 0.0).astype(np.int64)
            level = height[walking]
            nodes[walking, level] = self._children[node, low]
            gaps[walking, level] = gap * gap
            nodes[walking, level + 1] = self._children[node, 1 - low]
            gaps[walking, level + 1] = 0.0
            height[walking] += 2
            active = active[height[active] > 0]

    def _scan_leaf(
        self, queries: Floats, index: Ints, square: Floats, who: Ints, leaf: Ints
    ) -> None:
        if not len(who):
            return
        d = self._leaf_points[leaf] - queries[who][:, None, :]
        found = d[..., 0] * d[..., 0] + d[..., 1] * d[..., 1] + d[..., 2] * d[..., 2]
        keep_nearest(index, square, who, self._leaf_index[leaf], found)


def voxel_filter(points: Floats, size: float) -> Ints:
    """Indices, ascending, of the first point in every occupied cube of edge `size`."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    cell = np.floor(points / size).astype(np.int64) + _VOXEL_OFFSET
    key = (cell[:, 0] * _VOXEL_SPAN + cell[:, 1]) * _VOXEL_SPAN + cell[:, 2]
    return np.sort(np.unique(key, return_index=True)[1])
