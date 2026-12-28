"""core.kdtree: every answer equals the exhaustive search, ties included."""

import math

import numpy as np
import pytest

from slam.core.kdtree import Floats, Ints, KdTree, voxel_filter


def _exhaustive(points: Floats, queries: Floats, k: int, radius: float) -> tuple[Ints, Floats]:
    index = np.full((len(queries), k), -1, dtype=np.int64)
    square = np.full((len(queries), k), math.inf)
    for row, q in enumerate(queries):
        d = points - q
        s = d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1] + d[:, 2] * d[:, 2]
        order = [i for i in np.lexsort((np.arange(len(s)), s)) if s[i] <= radius * radius][:k]
        index[row, : len(order)] = order
        square[row, : len(order)] = s[order]
    return index, square


@pytest.mark.parametrize("k, radius", [(1, math.inf), (5, math.inf), (7, 0.4), (1, 0.05)])
@pytest.mark.parametrize("lattice", [False, True])
def test_neighbors_equal_the_exhaustive_search(k: int, radius: float, lattice: bool) -> None:
    """On the lattice most distances occur several times, so the order by index decides."""
    rng = np.random.default_rng(3)
    points, queries = rng.uniform(-1.0, 1.0, (600, 3)), rng.uniform(-1.2, 1.2, (80, 3))
    if lattice:
        points, queries = np.round(points * 4.0) / 4.0, np.round(queries * 4.0) / 4.0
    index, square = KdTree(points).nearest(queries, k, radius)
    wanted_index, wanted_square = _exhaustive(points, queries, k, radius)
    assert np.array_equal(index, wanted_index)
    assert np.array_equal(square, wanted_square)


def test_radius_is_inclusive_and_missing_neighbors_are_marked() -> None:
    tree = KdTree(np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]]))
    index, square = tree.nearest(np.array([[-1.0, 0.0, 0.0]]), 2, 1.0)
    assert index.tolist() == [[0, -1]]
    assert square.tolist() == [[1.0, math.inf]]


def test_empty_sets() -> None:
    index, square = KdTree(np.empty((0, 3))).nearest(np.zeros((2, 3)), 1)
    assert index.tolist() == [[-1], [-1]] and np.isinf(square).all()
    assert KdTree(np.zeros((3, 3))).nearest(np.empty((0, 3)), 2)[0].shape == (0, 2)


def test_voxel_filter_keeps_the_first_point_of_every_cube() -> None:
    points = np.array([
        [0.1, 0.1, 0.1], [0.9, 0.9, 0.9], [-0.1, 0.1, 0.1], [1.0, 0.0, 0.0], [-0.9, 0.5, 0.5],
    ])
    assert voxel_filter(points, 1.0).tolist() == [0, 2, 3]
    assert voxel_filter(np.empty((0, 3)), 1.0).tolist() == []
