"""core.lidar_features: features on known shapes, and lines and planes fitted to a map."""

import math

import numpy as np
import pytest
from conftest import square_room

from slam.core.kdtree import KdTree
from slam.core.lidar_features import Neighborhood, curvature, extract, map_pairs, unreliable


def test_curvature_of_a_right_angle() -> None:
    """Points one unit apart on two walls that meet in (3, 4, 0), five away from the sensor.
    With two neighbors on either side the differences sum to (3, 3, 0)."""
    points = np.array([[1.0, 4, 0], [2, 4, 0], [3, 4, 0], [3, 3, 0], [3, 2, 0]])
    got = curvature(points, np.zeros(5, dtype=np.int64), 2)
    assert got.tolist() == [-1.0, -1.0, math.sqrt(18.0) / (4.0 * 5.0), -1.0, -1.0]
    # On a straight wall with equal spacing the differences cancel.
    wall = np.array([[float(k), 4.0, 0.0] for k in range(-3, 4)])
    assert curvature(wall, np.zeros(7, dtype=np.int64), 2)[2:5].tolist() == [0.0, 0.0, 0.0]
    assert curvature(np.empty((0, 3)), np.empty(0, dtype=np.int64), 2).shape == (0,)


def test_curvature_grows_with_the_angle_of_incidence() -> None:
    """Rays 2 degrees apart. A wall that is hit at the angle a from its normal has the curvature
    (w + 1)(2 w + 1) / 6 D^2 tan(a) / cos(a) to second order in the angle D between the rays,
    and a right corner seen symmetrically about (w + 1) D / 2 at any distance."""
    step = math.radians(2.0)
    ring = np.zeros(11, dtype=np.int64)
    for degrees in (0.0, 30.0, 45.0):
        a = math.radians(degrees)
        wall = np.array([[3.0, 3.0 * math.tan(a + k * step), 0.0] for k in range(-5, 6)])
        want = 11.0 * step * step * math.tan(a) / math.cos(a)
        assert curvature(wall, ring, 5)[5] == pytest.approx(want, abs=0.001)
    for distance in (3.0, 8.0):
        tangent = [math.tan(k * step) for k in range(-5, 6)]
        corner = np.array([[distance / (1.0 + abs(t)), distance * t / (1.0 + abs(t)), 0.0]
                           for t in tangent])
        assert curvature(corner, ring, 5)[5] == pytest.approx(3.0 * step, abs=0.015)


def test_the_far_side_of_a_step_in_range_is_unreliable() -> None:
    distance = np.array([5.0, 5.0, 5.0, 2.0, 2.0, 2.0, 5.0, 5.0, 5.0])
    points = np.stack([distance, np.zeros(9), np.zeros(9)], axis=1)
    got = unreliable(points, np.zeros(9, dtype=np.int64), 2)
    assert np.flatnonzero(got).tolist() == [1, 2, 6, 7]


def test_features_lie_on_corners_and_on_flat_parts() -> None:
    points, ring, column = square_room()
    got = extract(points, ring, 5, 0.03, 0.4)
    # The rings that see only walls find their edges in the four corners of the room.
    high = got.edges[points[got.edges, 2] > 0.0]
    corner = np.abs(np.abs(points[high, 0]) - np.abs(points[high, 1]))
    assert len(high) >= 12 and corner.max() < 0.25
    assert (got.curvature[got.planes] <= 0.03).all() and len(got.planes) > 40
    assert set(got.edges) <= set(got.edge_targets)
    assert not set(got.edge_targets) & set(got.plane_targets)
    for r in range(8):
        own = np.sort(np.concatenate([got.edges[ring[got.edges] == r],
                                      got.planes[ring[got.planes] == r]]))
        position = np.searchsorted(np.flatnonzero(ring == r), own)
        assert (np.diff(position) > 5).all()


def test_lines_and_planes_fitted_to_the_map() -> None:
    line = np.array([[1.0, 1.0, 0.1 * k] for k in range(5)])
    plane = np.array([[0.1 * i, 0.1 * j, 0.0] for i in range(5) for j in range(5)])
    y = np.array([[0.9, 1.0, 0.2]])
    got = map_pairs(y, KdTree(line), True)
    assert np.allclose(got.q, [[1.0, 1.0, 0.2]])
    assert np.allclose(got.projector, [[1.0, 0.0, 0.0, 1.0, 0.0, 0.0]])
    assert not len(map_pairs(np.array([[0.2, 0.2, 0.1]]), KdTree(plane), True).who)
    flat = map_pairs(np.array([[0.2, 0.2, 0.1]]), KdTree(plane), False)
    assert np.allclose(flat.projector, [[0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
    assert not len(map_pairs(y, KdTree(line[:4]), False).who)  # fewer than five in reach


def test_the_neighborhood_decides_which_planes_count() -> None:
    """Points on a floor and on a wall that meet at x = 0. Ten neighbors reach around the edge
    and fit a slanted plane, which the limit on the thickness excludes."""
    floor = [[0.2 * i, 0.2 * j, 0.0] for i in range(1, 6) for j in range(5)]
    wall = [[0.0, 0.2 * j, 0.2 * k] for j in range(5) for k in range(6)]
    tree = KdTree(np.array(floor + wall))
    near_edge, far = np.array([[0.2, 0.4, 0.05]]), np.array([[0.9, 0.4, 0.05]])
    loose, strict = Neighborhood(10, 2.0, 0.1), Neighborhood(10, 2.0, 1e-4)
    slanted = map_pairs(near_edge, tree, False, loose)
    assert len(slanted.who) == 1 and slanted.projector[0, 5] < 0.99
    assert not len(map_pairs(near_edge, tree, False, strict).who)
    assert np.allclose(map_pairs(far, tree, False, strict).projector, [[0, 0, 0, 0, 0, 1]])
    assert not len(map_pairs(far, tree, False, Neighborhood(10, 0.2, 0.1)).who)
