"""Lens distortion and camera calibration, the page "Camera Model and Calibration".

The camera of core/camera has no lens. Here the normalized image point (x, y) = (X/Z, Y/Z)
is first displaced by radial and tangential distortion (Brown, Photogrammetric
Engineering 32(3), 1966) and then scaled to pixels. Calibration recovers both from
several views of a plane with known corners (Zhang, PAMI 22(11), 2000), without a skew
parameter. C++ mirror: slam/visual_geometry/camera_model.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.factors import diagonal, pose3_variable, to_pose3
from ..core.least_squares import (
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    build_system,
    factorize,
    optimize,
)
from ..core.linalg import nearest_rotation, null_vector
from ..core.rng import Rng
from ..core.se3 import act, multiply, skew
from ..core.types import Point, Pose3, Rotation, Vec3
from .dlt import Mat3, homography


@dataclass(frozen=True)
class Intrinsics:
    """Focal lengths and principal point in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class Distortion:
    k1: float = 0.0  # radial
    k2: float = 0.0
    p1: float = 0.0  # tangential
    p2: float = 0.0


def distort(d: Distortion, x: float, y: float) -> Point:
    """Normalized image point behind the lens."""
    r2 = x * x + y * y
    radial = 1.0 + r2 * (d.k1 + r2 * d.k2)
    return (
        x * radial + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x),
        y * radial + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y,
    )


def distortion_jacobian(d: Distortion, x: float, y: float) -> tuple[float, float, float]:
    """Derivative of `distort`, a symmetric 2x2 matrix, as (xx, xy, yy)."""
    r2 = x * x + y * y
    radial = 1.0 + r2 * (d.k1 + r2 * d.k2)
    slope = 2.0 * (d.k1 + 2.0 * r2 * d.k2)
    return (
        radial + slope * x * x + 2.0 * d.p1 * y + 6.0 * d.p2 * x,
        slope * x * y + 2.0 * d.p1 * x + 2.0 * d.p2 * y,
        radial + slope * y * y + 6.0 * d.p1 * y + 2.0 * d.p2 * x,
    )


def radius_limit(d: Distortion) -> float:
    """Radius up to which r (1 + k1 r^2 + k2 r^4) increases. Beyond it the polynomial maps
    two directions to one pixel and no longer describes a lens."""
    # Zeros of 1 + 3 k1 q + 5 k2 q^2 in q = r^2.
    a, b = 5.0 * d.k2, 3.0 * d.k1
    if a == 0.0:
        return math.sqrt(-1.0 / b) if b < 0.0 else math.inf
    disc = b * b - 4.0 * a
    if disc < 0.0:
        return math.inf
    root = math.sqrt(disc)
    # Citardauq form 2 / (-b -+ root), free of cancellation and of a division by small k2.
    zeros = [2.0 / den for den in (-b - root, -b + root) if den != 0.0]
    positive = [q for q in zeros if q > 0.0]
    return math.sqrt(min(positive)) if positive else math.inf


def undistort(d: Distortion, xd: float, yd: float) -> Point | None:
    """The point that `distort` maps to (xd, yd), by Newton's method. None when the point
    lies outside the region that the lens model covers."""
    x, y = xd, yd
    limit = radius_limit(d)
    if x * x + y * y > limit * limit:
        # A start beyond the turning point would run away from it.
        shrink = 0.9 * limit / math.sqrt(x * x + y * y)
        x, y = shrink * x, shrink * y
    for _ in range(30):
        px, py = distort(d, x, y)
        ex, ey = xd - px, yd - py
        xx, xy, yy = distortion_jacobian(d, x, y)
        det = xx * yy - xy * xy
        if not det > 0.0:
            return None
        dx = (yy * ex - xy * ey) / det
        dy = (xx * ey - xy * ex) / det
        x += dx
        y += dy
        if dx * dx + dy * dy <= 1e-24 * (1.0 + x * x + y * y):
            return (x, y) if x * x + y * y <= limit * limit else None
    return None


def to_pixel(k: Intrinsics, d: Distortion, p: Vec3) -> Point:
    """Pixel of the point p in the camera frame, p[2] > 0."""
    x, y = distort(d, p[0] / p[2], p[1] / p[2])
    return (k.fx * x + k.cx, k.fy * y + k.cy)


# --- calibration ---


def board_corners(cols: int, rows: int, square: float) -> list[Point]:
    """Inner corners of a checkerboard, centered on its origin, in the plane z = 0."""
    return [
        (square * (c - 0.5 * (cols - 1)), square * (r - 0.5 * (rows - 1)))
        for r in range(rows)
        for c in range(cols)
    ]


def observe_board(
    k: Intrinsics, d: Distortion, board: Pose3, corners: list[Point], sigma: float, rng: Rng
) -> list[Point]:
    """Pixels of all corners seen by a camera, with Gaussian errors. `board` is
    T_camera_board."""
    out: list[Point] = []
    for x, y in corners:
        u, v = to_pixel(k, d, act(board, (x, y, 0.0)))
        noisy = u + rng.gaussian(0.0, sigma)
        out.append((noisy, v + rng.gaussian(0.0, sigma)))
    return out


def intrinsics_from_homographies(views: list[Mat3]) -> Intrinsics | None:
    """Zhang's closed form without skew. Every view of the plane gives two equations on
    B = K^-T K^-1, which has five entries up to scale, so two views suffice. None when the
    views do not determine a camera, for instance when the planes are parallel."""
    rows: list[Vector] = []
    for h in views:
        a, b = (h[0], h[3], h[6]), (h[1], h[4], h[7])

        def form(p: Vec3, q: Vec3) -> Vector:
            """p^T B q as a row acting on (B11, B22, B13, B23, B33)."""
            return [
                p[0] * q[0], p[1] * q[1], p[0] * q[2] + p[2] * q[0],
                p[1] * q[2] + p[2] * q[1], p[2] * q[2],
            ]  # fmt: skip

        rows.append(form(a, b))
        rows.append([x - y for x, y in zip(form(a, a), form(b, b), strict=True)])
    # Entries of B span the square of the focal length. Scaling the columns to unit norm
    # keeps the small ones from drowning.
    scale: Vector = []
    for c in range(5):
        total = 0.0
        for row in rows:
            total += row[c] * row[c]
        if total == 0.0:
            return None
        scale.append(math.sqrt(total))
    x = null_vector([[row[c] / scale[c] for c in range(5)] for row in rows])
    b11, b22, b13, b23, b33 = (x[c] / scale[c] for c in range(5))
    if b11 == 0.0 or b22 == 0.0:
        return None
    lam = b33 - b13 * b13 / b11 - b23 * b23 / b22
    if not (lam / b11 > 0.0 and lam / b22 > 0.0):
        return None
    return Intrinsics(math.sqrt(lam / b11), math.sqrt(lam / b22), -b13 / b11, -b23 / b22)


def board_pose(k: Intrinsics, h: Mat3) -> Pose3:
    """T_camera_board from H ~ K [r1 r2 t]. Noise makes the columns non-orthogonal, so the
    nearest rotation is returned."""

    def ray(u: float, v: float, w: float) -> Vec3:
        return ((u - k.cx * w) / k.fx, (v - k.cy * w) / k.fy, w)

    a, b, t = ray(h[0], h[3], h[6]), ray(h[1], h[4], h[7]), ray(h[2], h[5], h[8])
    na = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    nb = math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
    s = 2.0 / (na + nb)
    if t[2] < 0.0:
        s = -s
    a = (s * a[0], s * a[1], s * a[2])
    b = (s * b[0], s * b[1], s * b[2])
    c = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    r = nearest_rotation((a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2]))
    return Pose3(r, (s * t[0], s * t[1], s * t[2]))


def _corner_residual(view: int, corner: Point, pixel: Point) -> Residual:
    """Measured minus predicted pixel. Variable 0 is (fx, fy, cx, cy, k1, k2), variable
    `view` is T_camera_board with a perturbation on the right."""
    target: Vec3 = (corner[0], corner[1], 0.0)

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        fx, fy, cx, cy, k1, k2 = values[0]
        pose = to_pose3(values[1])
        px, py, pz = act(pose, target)
        x, y = px / pz, py / pz
        d = Distortion(k1, k2)
        xd, yd = distort(d, x, y)
        xx, xy, yy = distortion_jacobian(d, x, y)
        r2 = x * x + y * y
        lens = [
            [-xd, 0.0, -1.0, 0.0, -(fx * x * r2), -(fx * x * r2 * r2)],
            [0.0, -yd, 0.0, -1.0, -(fy * y * r2), -(fy * y * r2 * r2)],
        ]
        # d(u, v)/d(point in the camera frame), then the motion R rho - R [X]_x phi.
        turned: Rotation = multiply(pose.r, skew(target))
        motion: Matrix = []
        for f, gx, gy in ((fx, xx, xy), (fy, xy, yy)):
            g = (f * gx / pz, f * gy / pz, -(f * (gx * x + gy * y) / pz))
            row = [
                -(g[0] * pose.r[c] + g[1] * pose.r[3 + c] + g[2] * pose.r[6 + c])
                for c in range(3)
            ]
            row += [
                g[0] * turned[c] + g[1] * turned[3 + c] + g[2] * turned[6 + c] for c in range(3)
            ]
            motion.append(row)
        return [pixel[0] - (fx * xd + cx), pixel[1] - (fy * yd + cy)], [lens, motion]

    return Residual((0, view), diagonal(1.0, 1.0), evaluate)


@dataclass(frozen=True)
class Calibration:
    intrinsics: Intrinsics
    distortion: Distortion  # k1 and k2 only
    boards: tuple[Pose3, ...]  # T_camera_board per view
    rms: float  # root mean square of the residual components, pixels
    sigma: Vector  # standard deviations of (fx, fy, cx, cy, k1, k2)
    closed_form: Intrinsics  # before the refinement
    iterations: int


def calibrate(corners: list[Point], views: list[list[Point]]) -> Calibration | None:
    """Closed form from the homographies, then maximum likelihood by Levenberg-Marquardt
    over the intrinsics, k1, k2 and every board pose. None when the closed form fails or
    the measurements do not determine all parameters."""
    maps = [homography(corners, pixels) for pixels in views]
    start = intrinsics_from_homographies(maps)
    if start is None:
        return None
    variables = [Variable([start.fx, start.fy, start.cx, start.cy, 0.0, 0.0], 6)]
    residuals: list[Residual] = []
    for i, (h, pixels) in enumerate(zip(maps, views, strict=True)):
        variables.append(pose3_variable(board_pose(start, h)))
        for corner, pixel in zip(corners, pixels, strict=True):
            residuals.append(_corner_residual(i + 1, corner, pixel))
    result = optimize(variables, residuals, Options(max_iterations=60, step_tolerance=1e-7))
    factor = factorize(build_system(variables, residuals, result.state))
    freedom = 2 * len(residuals) - 6 - 6 * len(views)
    if factor is None or freedom <= 0:
        return None
    cost = result.history[-1].cost
    lens_covariance = factor.covariance(0, 0)
    fx, fy, cx, cy, k1, k2 = result.state[0]
    if not (fx > 0.0 and fy > 0.0):
        return None
    return Calibration(
        Intrinsics(fx, fy, cx, cy),
        Distortion(k1, k2),
        tuple(to_pose3(v) for v in result.state[1:]),
        math.sqrt(cost / (2 * len(residuals))),
        [math.sqrt(lens_covariance[i][i] * (cost / freedom)) for i in range(6)],
        start,
        len(result.history) - 1,
    )
