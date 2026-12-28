"""loam: LiDAR odometry and mapping with edge and plane features (Zhang & Singh, LOAM, RSS
2014), and the ground-based variant of Shan & Englot (LeGO-LOAM, IROS 2018).

Every sweep passes through three stages.

1. Features. The curvature of a point is the length of the summed differences to its
   neighbors on the ring, divided by their number and by the range. Every ring is split into
   sectors, and each sector gives the points of largest curvature (edges) and of smallest
   curvature (planes), at some distance from each other. Points at the border of an occlusion
   and points on surfaces almost parallel to the beam are not selected.
2. Odometry, at the rate of the sweeps. An edge point is paired with a line through two edge
   points of the previous sweep that lie on different rings, a plane point with a plane
   through three points on two rings. The motion M = Exp(xi) during the sweep places a point
   measured at the fraction s of the sweep at Exp(s xi) p in the frame of the previous sweep,
   so the solution corrects the distortion at the same time.
3. Mapping, every `map_every` sweeps. The corrected features are aligned to the map: the line
   or plane is fitted to the five nearest map points. Then they are inserted into the map,
   which keeps one point per voxel.

Point-to-line and point-to-plane distances are e^T P e with the projectors P = I - u u^T and
P = n n^T, so both stages share the normal equations of core/alignment. Weights follow the
bisquare function.

variant = lego_loam labels ground points first. Plane features then come from the ground and
edge features from the rest, and the odometry is solved in two steps: z, roll and pitch from
the ground, then x, y and yaw from the edges.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.alignment import (
    Floats,
    Ints,
    moved,
    normal_equations,
    outer,
    shapes,
    solve_determined,
    squared_errors,
    step_pose,
)
from ..core.deskew import constant_velocity, deskew
from ..core.estimator import Capability, Estimator
from ..core.kdtree import KdTree, voxel_filter
from ..core.lidar import Lidar
from ..core.params import ParamSet
from ..core.se3 import IDENTITY, compose, inverse, planar_pose
from ..core.trace import TraceRecorder
from ..core.types import EstimateResult, Pose, Pose3, Step

STILL = Pose3(IDENTITY, (0.0, 0.0, 0.0))
_UNIT = np.array([[1.0, 0.0, 0.0, 1.0, 0.0, 1.0]])
# tan^2 of 10 degrees: the slope up to which two returns above each other are ground.
_GROUND_SLOPE = 0.031091204125763377
# A gap between neighboring returns above this share of the range is an occlusion border.
_GAP = 0.1
# Sectors of a ring, and features taken from one sector.
SECTORS = 4
EDGES, PLANES = 2, 4
# Points taken into account around a map feature.
_FIT = 5


@dataclass(frozen=True, eq=False)
class Features:
    """Indices into the returns of a scan. `edges` and `planes` are the few points that are
    aligned; `edge_targets` and `plane_targets` are the larger sets that the next sweep and
    the map are paired with."""

    edges: Ints
    planes: Ints
    edge_targets: Ints
    plane_targets: Ints
    curvature: Floats
    ground: Ints


def curvature(points: Floats, ring: Ints, window: int) -> Floats:
    """|sum over j of (x_i - x_j)| / (2 window |x_i|) with j over the `window` returns on
    either side on the same ring; -1 where a ring has too few returns on one side."""
    out = np.full(len(points), -1.0)
    for r in range(int(ring.max()) + 1 if len(ring) else 0):
        own = np.flatnonzero(ring == r)
        n = len(own)
        if n <= 2 * window:
            continue
        p = points[own]
        total = np.zeros((n - 2 * window, 3))
        center = p[window : n - window]
        for k in range(-window, window + 1):
            if k != 0:
                total = total + (center - p[window + k : n - window + k])
        square = total[:, 0] * total[:, 0] + total[:, 1] * total[:, 1] + total[:, 2] * total[:, 2]
        out[own[window : n - window]] = np.sqrt(square) / (2.0 * window * _range(center))
    return out


def _range(p: Floats) -> Floats:
    out: Floats = np.sqrt(p[:, 0] * p[:, 0] + p[:, 1] * p[:, 1] + p[:, 2] * p[:, 2])
    return out


def unreliable(points: Floats, ring: Ints) -> NDArrayBool:
    """Points whose neighborhood on the ring does not lie on one surface as seen from the
    sensor: the far side of an occlusion border, and returns on a surface almost parallel to
    the beam (both neighbors far away in depth)."""
    distance = _range(points)
    out = np.zeros(len(points), dtype=bool)
    for r in range(int(ring.max()) + 1 if len(ring) else 0):
        own = np.flatnonzero(ring == r)
        d = distance[own]
        if len(own) < 3:
            out[own] = True
            continue
        jump = d[1:] - d[:-1]
        # Before a rise the farther side is the later point, before a fall the earlier one.
        out[own[1:][jump > _GAP * d[:-1]]] = True
        out[own[:-1][-jump > _GAP * d[1:]]] = True
    return out
