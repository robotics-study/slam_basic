"""core.ikdtree: every operation against a plain list of points, the two balance criteria, and
the amount of rebuilding."""

import math

import numpy as np
import pytest

from slam.core.ikdtree import NONE, SMALL, IkdTree
from slam.core.types import Vec3


def _cloud(rng: np.random.Generator, n: int, size: float = 10.0) -> list[Vec3]:
    return [(float(p[0]), float(p[1]), float(p[2])) for p in rng.uniform(0.0, size, (n, 3))]


def _points(tree: IkdTree) -> list[Vec3]:
    return sorted(tree._point[s] for s in tree.slots())


def _check(tree: IkdTree) -> None:
    """What every node says about its subtree, and the two criteria."""

    def visit(node: int, hidden: bool) -> tuple[int, int, list[Vec3]]:
        if node == NONE:
            return 0, 0, []
        assert not hidden or tree._size[node] > 0
        below = hidden or tree._push[node]
        left, right = visit(tree._left[node], below), visit(tree._right[node], below)
        size = 1 + left[0] + right[0]
        dead = hidden or tree._deleted[node]
        points = left[2] + right[2] + ([] if dead else [tree._point[node]])
        assert tree._size[node] == size
        if not hidden:
            assert tree._invalid[node] == size - len(points)
            assert tree._gone[node] == (not points)
            if points:
                assert tree._low[node] == tuple(min(p[k] for p in points) for k in range(3))
                assert tree._high[node] == tuple(max(p[k] for p in points) for k in range(3))
                if size > SMALL:
                    assert max(left[0], right[0]) < 0.6 * (size - 1)
                    assert size - len(points) < 0.5 * size
        return size, size - len(points), points

    if tree._root != NONE and not tree._gone[tree._root]:
        visit(tree._root, False)


def _brute(points: np.ndarray, slots: list[int], q: np.ndarray, k: int, radius: float) -> list[int]:
    d = points[slots] - q
    square = d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] + d[:, 2] * d[:, 2]
    order = np.lexsort((np.array(slots), square))
    return [slots[i] for i in order[:k] if square[i] <= radius * radius]


@pytest.mark.parametrize("seed", [0, 1])
def test_random_operations_agree_with_a_list(seed: int) -> None:
    rng = np.random.default_rng(seed)
    expected = _cloud(rng, 200)
    tree = IkdTree(expected)
    for round_ in range(60):
        new = _cloud(rng, 25)
        for p in new:
            tree.insert(p)
        expected += new
        if round_ % 3 == 0:
            corner, edge = rng.uniform(-1.0, 9.0, 3), rng.uniform(0.5, 7.0, 3)
            low = (float(corner[0]), float(corner[1]), float(corner[2]))
            high = (low[0] + float(edge[0]), low[1] + float(edge[1]), low[2] + float(edge[2]))
            tree.delete_box(low, high)
            expected = [p for p in expected
                        if not all(low[k] <= p[k] < high[k] for k in range(3))]
        _check(tree)
        assert _points(tree) == sorted(expected)
        assert len(tree) == len(expected)
        queries = rng.uniform(-2.0, 12.0, (20, 3))
        for k, radius in ((1, math.inf), (5, 1.5)):
            index, square = tree.nearest(queries, k, radius)
            for row, q in enumerate(queries):
                want = _brute(tree.points, tree.slots(), q, k, radius)
                assert [i for i in index[row] if i >= 0] == want
                assert np.all(np.isinf(square[row, len(want):]))


def test_points_along_a_line_do_not_make_a_list() -> None:
    """Sorted input would give a tree of height n without rebalancing. The height stays below
    log n / log(1 / alpha), and every point is rebuilt O(log n) times."""
    n = 2000
    tree = IkdTree()
    for i in range(n):
        tree.insert((float(i), 0.0, 0.0))
    _check(tree)
    assert tree.height() <= math.log(n) / math.log(1.0 / 0.6) + SMALL
    assert tree.rebuilt / n < 3.0 * math.log2(n)


def test_a_box_that_covers_the_tree_only_sets_labels() -> None:
    rng = np.random.default_rng(3)
    tree = IkdTree(_cloud(rng, 500))
    before = tree.rebuilt
    tree.delete_box((-1.0, -1.0, -1.0), (11.0, 11.0, 11.0))
    assert len(tree) == 0 and tree.slots() == [] and tree.rebuilt == before
    index, square = tree.nearest(np.zeros((1, 3)), 2)
    assert index.tolist() == [[-1, -1]] and np.all(np.isinf(square))
    tree.insert((1.0, 2.0, 3.0))  # the labels reach the nodes on the way
    assert _points(tree) == [(1.0, 2.0, 3.0)]
    assert tree.nearest(np.zeros((1, 3)), 1)[1][0, 0] == 14.0


def test_deleted_points_leave_and_their_slots_are_used_again() -> None:
    rng = np.random.default_rng(4)
    tree = IkdTree(_cloud(rng, 300))
    for _ in range(20):
        tree.delete_box((0.0, 0.0, 0.0), (10.0, 10.0, 6.0))
        for p in _cloud(rng, 150):
            tree.insert(p)
        _check(tree)
    assert len(tree.points) < 2.5 * len(tree)


def test_downsampling_keeps_the_point_nearest_to_the_center() -> None:
    rng = np.random.default_rng(5)
    edge, tree, best = 1.0, IkdTree(), {}
    for p in _cloud(rng, 3000, 4.0):
        cell = tuple(math.floor(c / edge) for c in p)
        distance = sum((c - (i + 0.5) * edge) ** 2 for c, i in zip(p, cell, strict=True))
        kept = tree.insert_downsampled(p, edge)
        assert kept == (cell not in best or distance < best[cell][0])
        if kept:
            best[cell] = (distance, p)
    _check(tree)
    assert _points(tree) == sorted(p for _, p in best.values())


def test_a_box_includes_its_low_side_only() -> None:
    tree = IkdTree([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
    assert [tree._point[s] for s in tree.within((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))] == [
        (0.0, 0.0, 0.0)
    ]
    tree.delete_box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    assert _points(tree) == [(1.0, 0.0, 0.0)]


def test_the_empty_tree() -> None:
    tree = IkdTree()
    tree.delete_box((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    assert len(tree) == 0 and tree.height() == 0 and tree.points.shape == (0, 3)
    assert tree.nearest(np.zeros((2, 3)), 3)[0].tolist() == [[-1] * 3] * 2
