"""A 3D point from its images in several cameras with known poses, and how certain it is.

Linear triangulation is a null vector, the maximum likelihood estimate minimizes the
reprojection error (Hartley & Zisserman, Multiple View Geometry, 2nd ed., ch. 12), and
the inverse depth stays Gaussian where the depth does not (Civera, Davison & Montiel,
T-RO 24(5), 2008). C++ mirror: slam/visual_geometry/triangulation.hpp.
"""

from __future__ import annotations

import math

from ..core.camera import project, projection_jacobian
from ..core.factors import diagonal
from ..core.least_squares import (
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    cholesky,
    optimize,
    solve_cholesky,
    zeros,
)
from ..core.linalg import null_vector
from ..core.se3 import act_inverse, inverse, rotate
from ..core.types import CameraConfig, Point, Pose3, Vec3

# Homogeneous scale, relative to the unit null vector, below which the rays are parallel
# to working precision.
_AT_INFINITY = 1e-12


def triangulate(cameras: list[Pose3], points: list[Point]) -> Vec3 | None:
    """World point from its normalized image points in two or more cameras (T_world_camera).
    Minimizes the algebraic error. None when the rays are parallel."""
    rows: Matrix = []
    for camera, (x, y) in zip(cameras, points, strict=True):
        world = inverse(camera)
        r, t = world.r, world.t
        for a, k in ((x, 0), (y, 1)):
            rows.append([
                a * r[6] - r[3 * k], a * r[7] - r[3 * k + 1], a * r[8] - r[3 * k + 2],
                a * t[2] - t[k],
            ])  # fmt: skip
    x0, x1, x2, w = null_vector(rows)
    if abs(w) < _AT_INFINITY:
        return None
    return (x0 / w, x1 / w, x2 / w)


def _reprojection(pose: Pose3, camera: CameraConfig, pixel: Point) -> Residual:
    """Measured minus predicted pixel as a function of the world point."""

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        p = act_inverse(pose, (values[0][0], values[0][1], values[0][2]))
        u, v = project(camera, p)
        rows = [rotate(pose.r, (-a, -b, -c)) for a, b, c in projection_jacobian(camera, p)]
        return [pixel[0] - u, pixel[1] - v], [[list(row) for row in rows]]

    return Residual((0,), diagonal(1.0, 1.0), evaluate)


def refine(
    cameras: list[Pose3], camera: CameraConfig, pixels: list[Point], start: Vec3
) -> Vec3:
    """The point with the smallest sum of squared reprojection errors near `start`."""
    residuals = [_reprojection(c, camera, z) for c, z in zip(cameras, pixels, strict=True)]
    found = optimize([Variable([*start], 3)], residuals, Options(step_tolerance=1e-9)).state[0]
    return (found[0], found[1], found[2])


def reprojection_error(
    cameras: list[Pose3], camera: CameraConfig, pixels: list[Point], point: Vec3
) -> float:
    """Root mean square of the pixel residual components."""
    total = 0.0
    for pose, pixel in zip(cameras, pixels, strict=True):
        u, v = project(camera, act_inverse(pose, point))
        total += (pixel[0] - u) * (pixel[0] - u) + (pixel[1] - v) * (pixel[1] - v)
    return math.sqrt(total / (2 * len(cameras)))


def point_covariance(
    cameras: list[Pose3], camera: CameraConfig, sigma: float, point: Vec3
) -> Matrix | None:
    """First-order covariance of the estimated point for pixel errors of standard deviation
    `sigma`: the inverse of sum J^T J / sigma^2. None for parallel rays."""
    information = zeros(3, 3)
    for pose in cameras:
        for a, b, c in projection_jacobian(camera, act_inverse(pose, point)):
            j = rotate(pose.r, (a, b, c))
            for row in range(3):
                for col in range(3):
                    information[row][col] += j[row] * j[col] / (sigma * sigma)
    low = cholesky(information)
    if low is None:
        return None
    columns = [solve_cholesky(low, [1.0 if i == c else 0.0 for i in range(3)]) for c in range(3)]
    return [[columns[c][r] for c in range(3)] for r in range(3)]


def parallax(first: Pose3, second: Pose3, point: Vec3) -> float:
    """Angle between the rays from the two camera centers to the point (rad)."""
    a = (point[0] - first.t[0], point[1] - first.t[1], point[2] - first.t[2])
    b = (point[0] - second.t[0], point[1] - second.t[1], point[2] - second.t[2])
    x = a[1] * b[2] - a[2] * b[1]
    y = a[2] * b[0] - a[0] * b[2]
    z = a[0] * b[1] - a[1] * b[0]
    return math.atan2(math.sqrt(x * x + y * y + z * z), a[0] * b[0] + a[1] * b[1] + a[2] * b[2])


# --- depth and inverse depth ---


def inverse_depth_std(baseline: float, focal: float, sigma: float) -> float:
    """Standard deviation of 1 / z from two parallel cameras. The disparity f b / z has the
    standard deviation sqrt(2) sigma and is linear in 1 / z, so z does not matter."""
    return math.sqrt(2.0) * sigma / (focal * baseline)


def depth_std(depth: float, baseline: float, focal: float, sigma: float) -> float:
    """The same for the depth itself, to first order."""
    return depth * depth * inverse_depth_std(baseline, focal, sigma)


def depth_interval(rho: float, std: float, k: float) -> tuple[float, float]:
    """Depths whose inverse lies within k standard deviations of rho. The far end is
    infinite when that interval contains zero."""
    near, far = rho + k * std, rho - k * std
    return (1.0 / near if near > 0.0 else math.inf, 1.0 / far if far > 0.0 else math.inf)


def inverse_depth(second_from_first: Pose3, p: Point, q: Point) -> float | None:
    """rho such that the point (p, 1) / rho of the first camera appears at q in the second.
    With m = (p, 1), the image of R m + rho t is q, which is linear in rho. Zero is a point
    at infinity. None at the epipole, where every depth gives the same image."""
    v, t = rotate(second_from_first.r, (p[0], p[1], 1.0)), second_from_first.t
    ax, ay = q[0] * t[2] - t[0], q[1] * t[2] - t[1]
    norm = ax * ax + ay * ay
    if norm == 0.0:
        return None
    return (ax * (v[0] - q[0] * v[2]) + ay * (v[1] - q[1] * v[2])) / norm


def in_front_of_both(second_from_first: Pose3, p: Point, q: Point) -> bool:
    """Whether the point seen at p and q has positive depth in both cameras."""
    rho = inverse_depth(second_from_first, p, q)
    if rho is None or not rho > 0.0:
        return False
    # The point is (p, 1) / rho, so rho times its depth in the second camera is this.
    turned = rotate(second_from_first.r, (p[0], p[1], 1.0))[2]
    return turned + rho * second_from_first.t[2] > 0.0
