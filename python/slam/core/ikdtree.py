"""An incremental k-d tree for the point map of LiDAR odometry (Cai, Xu & Zhang, ikd-Tree, arXiv
2021; Xu et al., FAST-LIO2, T-RO 38(4), 2022).

Mirrors the C++ `core/ikdtree.hpp`. Every node, inner nodes included, holds one point. Points are
inserted one at a time, a box of points is deleted by labels, and only a subtree that has become
unbalanced or holds too many deleted points is built again.

A node counts the nodes of its subtree and the deleted ones among them, and keeps the bounding
box of the points that are left. `gone` says that the whole subtree is deleted. The label `push`
says that the children do not know this yet: it is handed down when an operation next passes.

Unlike the published code this one rebuilds large subtrees in the same thread as well.
"""

from __future__ import annotations

import math
from collections.abc import Iterable

import numpy as np

from numpy.typing import NDArray

from .kdtree import Floats, Ints, keep_nearest
from .types import Vec3

Bools = NDArray[np.bool_]

NONE = -1
# A subtree of up to this many nodes is never rebuilt. Two nodes alone can not satisfy the balance
# criterion, and searching a few nodes too many costs less than building them again.
SMALL = 10


class IkdTree:
    """Points are addressed by their slot, the row in `points`. The slot of a deleted point is
    used again after the rebuild that removes it."""

    def __init__(
        self, points: Iterable[Vec3] = (), balance: float = 0.6, deletion: float = 0.5
    ) -> None:
        self._balance = balance
        self._deletion = deletion
        self._point: list[Vec3] = []
        self._axis: list[int] = []
        self._left: list[int] = []
        self._right: list[int] = []
        self._size: list[int] = []
        self._invalid: list[int] = []
        self._deleted: list[bool] = []
        self._gone: list[bool] = []
        self._push: list[bool] = []
        self._low: list[Vec3] = []
        self._high: list[Vec3] = []
        self._free: list[int] = []
        self._arrays: _Arrays | None = None  # the nodes for numpy, until the next change
        self.rebuilt = 0  # points in all rebuilt subtrees so far
        self._root = self._build([self._slot(p) for p in points])

    def __len__(self) -> int:
        return self._size[self._root] - self._invalid[self._root] if self._root != NONE else 0

    @property
    def points(self) -> Floats:
        return self._nodes().point

    def slots(self) -> list[int]:
        """The slots of the points that are not deleted, ascending."""
        found: list[int] = []
        self._flatten(self._root, found, None)
        return sorted(found)

    def height(self) -> int:
        """Nodes on the longest path from the root."""
        height, level = 0, [self._root] if self._root != NONE else []
        while level:
            height += 1
            level = [c for n in level for c in (self._left[n], self._right[n]) if c != NONE]
        return height

    # Changes

    def insert(self, point: Vec3) -> None:
        self._arrays = None
        self._root = self._insert(self._root, self._slot(point), 0)

    def insert_downsampled(self, point: Vec3, edge: float) -> bool:
        """Of the points in the cube of edge `edge` that contains `point`, keep the one nearest
        to its center. Returns whether that is the new one."""
        cell = [math.floor(c / edge) for c in point]
        low = (cell[0] * edge, cell[1] * edge, cell[2] * edge)
        high = ((cell[0] + 1) * edge, (cell[1] + 1) * edge, (cell[2] + 1) * edge)
        center = (0.5 * (low[0] + high[0]), 0.5 * (low[1] + high[1]), 0.5 * (low[2] + high[2]))
        own = _square(point, center)
        present = self.within(low, high)
        if any(_square(self._point[s], center) <= own for s in present):
            return False
        if present:
            self.delete_box(low, high)
        self.insert(point)
        return True

    def delete_box(self, low: Vec3, high: Vec3) -> None:
        """Delete every point p with low <= p < high in all coordinates."""
        self._arrays = None
        self._root = self._delete(self._root, low, high)

    def _slot(self, point: Vec3) -> int:
        """A leaf that holds `point`."""
        if self._free:
            node = self._free.pop()
        else:
            node = len(self._point)
            self._point.append(point)
            for ints in (self._axis, self._left, self._right, self._size, self._invalid):
                ints.append(0)
            for flags in (self._deleted, self._gone, self._push):
                flags.append(False)
            self._low.append(point)
            self._high.append(point)
        self._point[node] = point
        self._axis[node] = 0
        self._left[node] = self._right[node] = NONE
        self._deleted[node] = self._push[node] = False
        self._update(node)
        return node

    def _update(self, node: int) -> None:
        """Recompute what a node knows about its subtree from its children."""
        size, invalid = 1, int(self._deleted[node])
        gone = self._deleted[node]
        low = high = self._point[node]
        empty = gone
        for child in (self._left[node], self._right[node]):
            if child == NONE:
                continue
            size += self._size[child]
            invalid += self._invalid[child]
            if self._gone[child]:
                continue
            a, b = self._low[child], self._high[child]
            if empty:
                low, high, empty = a, b, False
            else:
                low = (min(low[0], a[0]), min(low[1], a[1]), min(low[2], a[2]))
                high = (max(high[0], b[0]), max(high[1], b[1]), max(high[2], b[2]))
            gone = False
        self._size[node], self._invalid[node], self._gone[node] = size, invalid, gone
        self._low[node], self._high[node] = low, high

    def _hand_down(self, node: int) -> None:
        if not self._push[node]:
            return
        for child in (self._left[node], self._right[node]):
            if child != NONE:
                self._mark_gone(child)
        self._push[node] = False

    def _mark_gone(self, node: int) -> None:
        self._deleted[node] = self._gone[node] = self._push[node] = True
        self._invalid[node] = self._size[node]

    def _insert(self, node: int, slot: int, axis: int) -> int:
        if node == NONE:
            self._axis[slot] = axis
            return slot
        self._hand_down(node)
        axis = self._axis[node]
        if self._point[slot][axis] < self._point[node][axis]:
            self._left[node] = self._insert(self._left[node], slot, (axis + 1) % 3)
        else:
            self._right[node] = self._insert(self._right[node], slot, (axis + 1) % 3)
        self._update(node)
        return self._rebalanced(node)

    def _delete(self, node: int, low: Vec3, high: Vec3) -> int:
        if node == NONE or self._gone[node] or not self._meets(node, low, high):
            return node
        if _inside(self._low[node], low, high) and _inside(self._high[node], low, high):
            self._mark_gone(node)
            return node
        self._hand_down(node)
        if _inside(self._point[node], low, high):
            self._deleted[node] = True
        self._left[node] = self._delete(self._left[node], low, high)
        self._right[node] = self._delete(self._right[node], low, high)
        self._update(node)
        return self._rebalanced(node)

    def _meets(self, node: int, low: Vec3, high: Vec3) -> bool:
        a, b = self._low[node], self._high[node]
        return all(a[k] < high[k] and b[k] >= low[k] for k in range(3))

    # Balance

    def _rebalanced(self, node: int) -> int:
        """The root of the subtree, built again if it violates one of the two criteria."""
        size = self._size[node]
        if size <= SMALL:
            return node
        larger = max(self._size[c] if c != NONE else 0
                     for c in (self._left[node], self._right[node]))
        if (larger < self._balance * float(size - 1)
                and self._invalid[node] < self._deletion * float(size)):
            return node
        valid: list[int] = []
        self._flatten(node, valid, self._free)
        self.rebuilt += len(valid)
        return self._build(valid)

    def _flatten(self, node: int, valid: list[int], removed: list[int] | None) -> None:
        """Append the slots of the subtree from left to right to `valid`, those of its deleted
        points to `removed`."""
        if node == NONE or (removed is None and self._gone[node]):
            return
        self._hand_down(node)
        self._flatten(self._left[node], valid, removed)
        if not self._deleted[node]:
            valid.append(node)
        elif removed is not None:
            removed.append(node)
        self._flatten(self._right[node], valid, removed)

    def _build(self, slots: list[int]) -> int:
        """A balanced subtree. The median along the axis on which the points spread most becomes
        the root."""
        if not slots:
            return NONE
        columns = [[self._point[s][k] for s in slots] for k in range(3)]
        spread = [max(c) - min(c) for c in columns]
        axis = spread.index(max(spread))
        ordered = sorted(slots, key=lambda s: (self._point[s][axis], s))
        middle = len(ordered) // 2
        node = ordered[middle]
        self._axis[node] = axis
        self._left[node] = self._build(ordered[:middle])
        self._right[node] = self._build(ordered[middle + 1 :])
        self._update(node)
        return node

    # Queries

    def within(self, low: Vec3, high: Vec3) -> list[int]:
        """The slots of the points p with low <= p < high in all coordinates."""
        found: list[int] = []
        stack = [self._root]
        while stack:
            node = stack.pop()
            if node == NONE or self._gone[node] or not self._meets(node, low, high):
                continue
            if not self._deleted[node] and _inside(self._point[node], low, high):
                found.append(node)
            stack += (self._right[node], self._left[node])
        return found

    def nearest(
        self, queries: Floats, k: int = 1, radius: float = math.inf
    ) -> tuple[Ints, Floats]:
        """The k nearest points within `radius` (inclusive) of every row of `queries`, as slots
        and squared distances like KdTree.nearest. A subtree is skipped when its bounding box is
        farther away than the k-th neighbor found so far."""
        queries = np.asarray(queries, dtype=np.float64).reshape(-1, 3)
        m, none = len(queries), len(self._point)
        index = np.full((m, k), none, dtype=np.int64)
        square = np.full((m, k), radius * radius)
        if len(self) and m:
            self._search(queries, index, square)
        missing = index == none
        index[missing] = -1
        square[missing] = math.inf
        return index, square

    def _search(self, queries: Floats, index: Ints, square: Floats) -> None:
        """All queries walk the tree in lockstep: every round, each one takes the next node from
        its own stack."""
        nodes = self._nodes()
        m = len(queries)
        stack = np.full((m, self.height() + 1), self._root, dtype=np.int64)
        gaps = np.zeros(stack.shape)
        top = np.ones(m, dtype=np.int64)
        active = np.arange(m)
        while len(active):
            top[active] -= 1
            node, gap = stack[active, top[active]], gaps[active, top[active]]
            near = gap <= square[active, -1]
            who, node = active[near], node[near]
            own = ~nodes.deleted[node]
            d = nodes.point[node[own]] - queries[who[own]]
            found = d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] + d[:, 2] * d[:, 2]
            better = found <= square[who[own], -1]
            keep_nearest(index, square, who[own][better], node[own][better][:, None],
                         found[better][:, None])
            children = np.stack([nodes.left[node], nodes.right[node]], axis=1)
            far = nodes.box_distance(children, queries[who])
            order = np.argsort(-far, axis=1, kind="stable")  # the nearer child is taken first
            for rank in range(2):
                child = np.take_along_axis(children, order[:, rank : rank + 1], axis=1)[:, 0]
                away = np.take_along_axis(far, order[:, rank : rank + 1], axis=1)[:, 0]
                there = away < math.inf
                own_who = who[there]
                stack[own_who, top[own_who]] = child[there]
                gaps[own_who, top[own_who]] = away[there]
                top[own_who] += 1
            active = active[top[active] > 0]

    def _nodes(self) -> _Arrays:
        if self._arrays is None:
            self._arrays = _Arrays(
                np.array(self._point, dtype=np.float64).reshape(-1, 3),
                np.array(self._left, dtype=np.int64), np.array(self._right, dtype=np.int64),
                np.array(self._deleted, dtype=np.bool_), np.array(self._gone, dtype=np.bool_),
                np.array(self._low, dtype=np.float64).reshape(-1, 3),
                np.array(self._high, dtype=np.float64).reshape(-1, 3),
            )
        return self._arrays


class _Arrays:
    """The nodes as arrays, for queries that are answered together."""

    def __init__(
        self, point: Floats, left: Ints, right: Ints, deleted: Bools, gone: Bools, low: Floats,
        high: Floats,
    ) -> None:
        self.point, self.left, self.right, self.deleted = point, left, right, deleted
        self._gone, self._low, self._high = gone, low, high

    def box_distance(self, node: Ints, query: Floats) -> Floats:
        """Squared distance of every query to the boxes of the nodes in its row; infinite where
        there is no node or no point left below it."""
        q = query[:, None, :]
        outside = np.maximum(np.maximum(self._low[node] - q, q - self._high[node]), 0.0)
        square = outside[..., 0] * outside[..., 0] + outside[..., 1] * outside[..., 1] + (
            outside[..., 2] * outside[..., 2]
        )
        out: Floats = np.where((node == NONE) | self._gone[node], math.inf, square)
        return out


def _square(a: Vec3, b: Vec3) -> float:
    x, y, z = a[0] - b[0], a[1] - b[1], a[2] - b[2]
    return x * x + y * y + z * z


def _inside(p: Vec3, low: Vec3, high: Vec3) -> bool:
    return all(low[k] <= p[k] < high[k] for k in range(3))
