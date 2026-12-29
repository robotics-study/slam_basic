"""Edge and plane features of a LiDAR scan, and the lines and planes of a map of such features.

Mirrors the C++ `core/lidar_features.hpp`. The selection follows LOAM (Zhang & Singh, RSS 2014):
the curvature of a point is the length of the summed differences to its neighbors on the ring,
divided by their number and by the range. Every ring is split into sectors, and each sector
gives the points of largest curvature (edges) and of smallest curvature (planes), at some
distance from each other. Returns behind an occlusion border and returns on a surface almost
parallel to the beam are not selected.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .alignment import Floats, Ints, lengths, outer, shapes
from .kdtree import NearestPoints, voxel_filter

Bools = NDArray[np.bool_]

_UNIT = np.array([[1.0, 0.0, 0.0, 1.0, 0.0, 1.0]])
# A step in range between adjacent returns above this share of the nearer one is not a
# surface that the sensor sees at a usable angle.
_GAP = 0.1
SECTORS = 4
# Features to align and targets, per sector.
EDGES, EDGE_TARGETS, PLANES = 2, 10, 4
# Ratio of the two largest eigenvalues from which the points form a line.
_LINE_RATIO = 3.0


@dataclass(frozen=True, eq=False)
class Features:
    """Indices into the returns of a scan. `edges` and `planes` are the few returns that are
    aligned. `edge_targets` and `plane_targets` are the larger sets that the next sweep is
    paired with and that the map consists of."""

    edges: Ints
    planes: Ints
    edge_targets: Ints
    plane_targets: Ints
    curvature: Floats
    ground: Bools


def _rings(ring: Ints) -> list[Ints]:
    """The returns of every ring, in firing order."""
    return [np.flatnonzero(ring == r) for r in range(int(np.max(ring, initial=-1)) + 1)]


def curvature(points: Floats, ring: Ints, window: int) -> Floats:
    """|sum over j of (x_i - x_j)| / (2 window |x_i|) with j over the `window` returns on
    either side on the same ring; -1 where a side has fewer returns."""
    out = np.full(len(points), -1.0)
    for own in _rings(ring):
        n = len(own)
        if n <= 2 * window:
            continue
        p = points[own]
        center = p[window : n - window]
        total = np.zeros(center.shape)
        for k in range(-window, window + 1):
            if k != 0:
                total += center - p[window + k : n - window + k]
        out[own[window : n - window]] = lengths(total) / (2.0 * float(window) * lengths(center))
    return out


def unreliable(points: Floats, ring: Ints, window: int) -> Bools:
    """The `window` returns on the far side of every step in range. Behind an occlusion
    border the end of the visible surface moves with the sensor, and on a surface almost
    parallel to the beam the steps are large as well."""
    distance = lengths(points)
    out = np.zeros(len(points), dtype=np.bool_)
    for own in _rings(ring):
        d = distance[own]
        step = d[1:] - d[:-1]
        for k in np.flatnonzero(step > _GAP * d[:-1]).tolist():
            out[own[k + 1 : k + 1 + window]] = True
        for k in np.flatnonzero(-step > _GAP * d[1:]).tolist():
            out[own[max(0, k + 1 - window) : k + 1]] = True
    return out


def _pick(ordered: Ints, allowed: Bools, taken: Bools, window: int, count: int) -> list[int]:
    """The first `count` allowed positions that are farther than `window` from every position
    taken before. Marks the surroundings of each one as taken."""
    found: list[int] = []
    for k in ordered.tolist():
        if len(found) == count:
            break
        if allowed[k] and not taken[k]:
            found.append(k)
            taken[max(0, k - window) : k + window + 1] = True
    return found


def _sorted(found: list[int]) -> Ints:
    return np.array(sorted(found), dtype=np.int64)


def extract(
    points: Floats, ring: Ints, window: int, threshold: float, spacing: float,
    ground: Bools | None = None,
) -> Features:
    """Select the features of a scan. Of the plane targets, every ring keeps one in each cube
    of edge `spacing`: the normal of a plane through three close points is mostly noise. With
    `ground`, planes are taken from it only and edges from the other returns only."""
    c = curvature(points, ring, window)
    usable = (c >= 0.0) & ~unreliable(points, ring, window)
    edge_ok = usable & (c > threshold)
    plane_ok = usable & (c <= threshold)
    if ground is not None:
        edge_ok &= ~ground
        plane_ok &= ground
    edges: list[int] = []
    edge_targets: list[int] = []
    planes: list[int] = []
    plane_targets: list[int] = []
    for own in _rings(ring):
        own_c = c[own]
        taken = np.zeros(len(own), dtype=np.bool_)
        for sector in range(SECTORS):
            a, b = len(own) * sector // SECTORS, len(own) * (sector + 1) // SECTORS
            rising = a + np.argsort(own_c[a:b], kind="stable")
            falling = a + np.argsort(-own_c[a:b], kind="stable")
            sharp = _pick(falling, edge_ok[own], taken, window, EDGE_TARGETS)
            edges += own[sharp[:EDGES]].tolist()
            edge_targets += own[sharp].tolist()
            planes += own[_pick(rising, plane_ok[own], taken, window, PLANES)].tolist()
        flat = own[plane_ok[own]]
        plane_targets += flat[voxel_filter(points[flat], spacing)].tolist()
    return Features(
        _sorted(edges),
        _sorted(planes),
        _sorted(edge_targets),
        _sorted(plane_targets),
        c,
        ground if ground is not None else np.zeros(len(points), dtype=np.bool_),
    )


@dataclass(frozen=True, eq=False)
class Pairs:
    """Errors e = y - q of transformed points, each with the projector onto the directions
    that count."""

    who: Ints  # row of the feature that each pair belongs to
    q: Floats
    projector: Floats


def line_projector(direction: Floats) -> Floats:
    unit = direction / lengths(direction)[:, None]
    out: Floats = _UNIT - outer(unit)
    return out


@dataclass(frozen=True)
class Neighborhood:
    """The map points that a line or a plane is fitted to."""

    count: int = 5
    radius: float = 1.0  # largest distance of a point from the feature
    spread: float = 0.01  # variance across the plane (m^2) from which there is no plane


DENSE_MAP = Neighborhood()


def map_pairs(y: Floats, tree: NearestPoints, line: bool, near: Neighborhood = DENSE_MAP) -> Pairs:
    """Lines or planes fitted to the nearest map points."""
    index, _ = tree.nearest(y, near.count, near.radius)
    who = np.flatnonzero(index[:, near.count - 1] >= 0)
    shape = shapes(tree.points, index[who])
    if line:
        good = shape.values[:, 0] > _LINE_RATIO * shape.values[:, 1]
        return Pairs(who[good], shape.mean[good], _UNIT - outer(shape.axes[good, 0]))
    good = shape.values[:, 2] < near.spread
    return Pairs(who[good], shape.mean[good], outer(shape.axes[good, 2]))
