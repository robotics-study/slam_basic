"""The filter that FAST-LIO and FAST-LIO2 share: the error state of core/error_state, corrected
by the distances of LiDAR points to the planes of a point map.

Mirrors the C++ `core/lidar_inertial.hpp`. The estimators differ in the points they take from a
sweep and in the structure of their map; both are passed to `correct`.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from .alignment import Floats, moved, normal_equations, squared_errors
from .deskew import PoseAt, backward_propagation
from .error_state import (
    DIM,
    Belief,
    InertialState,
    Information,
    Update,
    iterated_update,
    propagate,
)
from .kdtree import NearestPoints
from .least_squares import Matrix, Vector, zeros
from .lidar_features import Neighborhood, map_pairs
from .linalg import congruence
from .params import ParamSet
from .strapdown import ImuBias, ImuNoise, NavState
from .types import ImuSample, Pose3, StartState


@dataclass(frozen=True)
class Observation:
    """H^T R^-1 H and H^T R^-1 r over (dtheta, dp), and the number of planes they come from."""

    lam: Matrix
    b: Vector
    planes: int


def observe(
    nav: NavState, features: Floats, tree: NearestPoints, near: Neighborhood, sigma: float,
    max_residual: float,
) -> Observation:
    """The distances of the features, seen from the pose of `nav`, to the planes of the map.
    `sigma` is their standard deviation; from `max_residual` on a feature is not used."""
    y = moved(Pose3(nav.r, nav.p), features)
    pairs = map_pairs(y, tree, line=False, near=near)
    y = y[pairs.who]
    e = y - pairs.q
    used = squared_errors(e, pairs.projector) < max_residual * max_residual
    count = int(np.count_nonzero(used))
    h, g = normal_equations(
        y[used] - np.array(nav.p), e[used], pairs.projector[used],
        np.full(count, 1.0 / (sigma * sigma)),
    )
    # normal_equations moves the points by (rho, phi) about the body: rho = dp, phi = R dtheta.
    r = nav.r
    turned = [[0.0, 0.0, 0.0, r[c], r[3 + c], r[6 + c]] for c in range(3)]
    shifted = [[1.0 if k == c else 0.0 for k in range(6)] for c in range(3)]
    by_error = turned + shifted
    b = [0.0] * 6
    for c in range(6):
        for k in range(6):
            b[c] -= by_error[c][k] * g[k]
    return Observation(congruence(by_error, h), b, count)


class LidarInertialFilter:
    """The belief, and the IMU samples of the sweep in progress. The start pose defines the world
    frame, so rotation and position start without uncertainty."""

    def __init__(self, params: ParamSet, start: StartState) -> None:
        get = params.get_float
        self._noise = ImuNoise(
            get("sigma_gyro"), get("sigma_accel"), get("sigma_gyro_walk"), get("sigma_accel_walk")
        )
        thickness = get("plane_thickness")
        self._near = Neighborhood(
            params.get_int("neighbors"), get("neighbor_radius"), thickness * thickness
        )
        self._sigma = get("sigma_plane")
        self._max_residual = get("max_residual")
        self._iterations = params.get_int("iterations")
        self._tolerance = get("tolerance")
        self._samples: list[ImuSample] = []  # since the end of the previous sweep
        nav = NavState(start.pose.r, start.pose.t, start.velocity)
        self.belief = Belief(
            InertialState(nav, ImuBias(), (0.0, 0.0, -get("gravity"))),
            diagonal((
                0.0, 0.0, get("sigma_velocity"), get("sigma_gyro_bias"), get("sigma_accel_bias"),
                get("sigma_gravity"),
            )),
        )
        # Results of the last correction, read by tests and figures.
        self.last_update: Update | None = None
        self.planes = 0

    @property
    def pose(self) -> Pose3:
        return Pose3(self.belief.state.nav.r, self.belief.state.nav.p)

    def propagate(self, samples: Sequence[ImuSample]) -> None:
        for sample in samples:
            if self._samples:
                self.belief = propagate(self.belief, self._samples[-1], sample, self._noise)
            self._samples.append(sample)

    def end_sweep(self) -> PoseAt:
        """The motion during the sweep that has just ended, for the correction of its points.
        The last sample stays, since the next sweep starts with it."""
        x = self.belief.state
        samples, self._samples = self._samples, self._samples[-1:]
        return backward_propagation(samples, x.nav, x.bias, x.gravity)

    def correct(self, points: Floats, tree: NearestPoints) -> None:
        """The iterated update with the planes of the map nearest to `points`, which are given
        in the body frame at the end of the sweep."""

        def measure(x: InertialState) -> Information:
            seen = observe(x.nav, points, tree, self._near, self._sigma, self._max_residual)
            self.planes = seen.planes
            info = Information(zeros(DIM, DIM), [0.0] * DIM)
            for r in range(6):
                info.b[r] = seen.b[r]
                info.lam[r][:6] = seen.lam[r]
            return info

        self.last_update = iterated_update(self.belief, measure, self._iterations, self._tolerance)
        self.belief = self.last_update.belief


def diagonal(sigmas: tuple[float, ...]) -> Matrix:
    """The covariance with the variance sigma^2 on the three axes of every part."""
    cov = zeros(DIM, DIM)
    for part, sigma in enumerate(sigmas):
        for i in range(3 * part, 3 * part + 3):
            cov[i][i] = sigma * sigma
    return cov
