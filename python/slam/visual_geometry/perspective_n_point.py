"""The pose of a calibrated camera from points with known positions, the page
"Perspective-n-Point".

Three points leave up to four poses, the roots of a quartic (Grunert, 1841, in the form of
Haralick et al., IJCV 13(3), 1994). Many points are reduced to four control points and a
null space (Lepetit, Moreno-Noguer & Fua, EPnP, IJCV 81(2), 2009). Both only start the
minimization of the reprojection error, and RANSAC over three-point samples removes wrong
matches. Every pose is T_world_camera, rays are normalized image points.
C++ mirror: slam/visual_geometry/perspective_n_point.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.camera import back_project, pose_jacobian, project
from ..core.factors import pose3_variable, to_pose3
from ..core.least_squares import (
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    cholesky,
    householder_qr,
    optimize,
    solve_upper,
    zeros,
)
from ..core.linalg import null_space, spd_inverse, svd
from ..core.ransac import Trial, ransac
from ..core.reprojection import point3_variable, reprojection_residual
from ..core.rng import Rng
from ..core.se3 import act_inverse, multiply, rotate, transpose
from ..core.similarity import align_points, rigid
from ..core.types import CameraConfig, Point, Pose3, Rotation, Vec3

SAMPLE_SIZE = 3
MIN_EPNP = 5  # four points leave a null space of four dimensions, which is not handled
_MAX_REESTIMATIONS = 5

# Relative size below which a polynomial value is rounding noise. A double root touches
# zero without a change of sign and is only found this way.
_ROOT_NOISE = 1e-12
# Denominator of u below which numerator and denominator vanish together.
_SINGULAR = 1e-6
# Relative error of the law of cosines above which a candidate is no solution.
_CONSISTENT = 1e-9
# Relative difference of the distances below which two solutions are the same.
_SAME = 1e-6
# Extent of the points across their best plane, relative to their extent along it, below
# which three control points replace four.
_FLAT = 1e-4


# --- three points ---


def _value(c: Vector, x: float) -> tuple[float, float]:
    """The polynomial at x (highest power first) and the scale of its rounding error."""
    value = size = 0.0
    for a in c:
        value = value * x + a
        size = size * abs(x) + abs(a)
    return value, _ROOT_NOISE * size


def real_roots(c: Vector) -> Vector:
    """Real roots of a polynomial, ascending, a multiple root once. Between two roots of
    the derivative the polynomial is monotone, so bisection finds every crossing."""
    while c and c[0] == 0.0:
        c = c[1:]
    degree = len(c) - 1
    if degree < 1:
        return []
    if degree == 1:
        return [-c[1] / c[0]]
    bound = 0.0
    for a in c[1:]:
        bound = max(bound, abs(a / c[0]))
    bound += 1.0
    turning = real_roots([a * float(degree - k) for k, a in enumerate(c[:-1])])
    nodes = [-bound, *turning, bound]
    values: Vector = []
    for x in nodes:
        value, noise = _value(c, x)
        values.append(0.0 if abs(value) <= noise else value)
    roots: Vector = []
    for k in range(len(nodes)):
        if values[k] == 0.0:
            roots.append(nodes[k])
        if k + 1 == len(nodes) or not values[k] * values[k + 1] < 0.0:
            continue
        low, high = nodes[k], nodes[k + 1]
        while True:
            middle = 0.5 * (low + high)
            if not low < middle < high:
                break
            if (_value(c, middle)[0] < 0.0) == (values[k] < 0.0):
                low = middle
            else:
                high = middle
        roots.append(low)
    return roots


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _minus(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a: Vec3) -> Vec3:
    n = math.sqrt(_dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


@dataclass(frozen=True)
class Triangle:
    """What the law of cosines needs: squared sides opposite to the points 1, 2, 3 and
    cosines of the angles between the rays that bound them."""

    sides: Vec3
    cosines: Vec3


def triangle(points: list[Vec3], rays: list[Point]) -> Triangle:
    j = [_unit((x, y, 1.0)) for x, y in rays]
    a, b, c = (_minus(points[p], points[q]) for p, q in ((1, 2), (0, 2), (0, 1)))
    return Triangle(
        (_dot(a, a), _dot(b, b), _dot(c, c)), (_dot(j[1], j[2]), _dot(j[0], j[2]), _dot(j[0], j[1]))
    )


def quartic(tri: Triangle) -> Vector:
    """Coefficients of the quartic in v = s3 / s1, highest power first."""
    (a, b, c), (ca, cb, cg) = tri.sides, tri.cosines
    q, r = (a - c) / b, c / b
    n0, n1, n2 = q - 1.0, -2.0 * q * cb, 1.0 + q
    d0, d1 = -2.0 * ca, 2.0 * cg
    e0, e1, e2 = d0 * d0, 2.0 * d0 * d1, d1 * d1
    s = -2.0 * cb
    return [
        n0 * n0 - r * e0,
        2.0 * n0 * n1 - 2.0 * cg * (n0 * d0) - r * (e1 + s * e0),
        e0 + (n1 * n1 + 2.0 * n0 * n2) - 2.0 * cg * (n0 * d1 + n1 * d0)
        - r * (e2 + s * e1 + e0),
        e1 + 2.0 * n1 * n2 - 2.0 * cg * (n1 * d1 + n2 * d0) - r * (s * e2 + e1),
        e2 + n2 * n2 - 2.0 * cg * (n2 * d1) - r * e2,
    ]  # fmt: skip


def _law_of_cosines(tri: Triangle, s: Vec3) -> Vec3:
    """Squared sides of the triangle at these distances minus the given ones."""
    (a, b, c), (ca, cb, cg) = tri.sides, tri.cosines
    return (
        s[1] * s[1] + s[2] * s[2] - 2.0 * s[1] * s[2] * ca - a,
        s[0] * s[0] + s[2] * s[2] - 2.0 * s[0] * s[2] * cb - b,
        s[0] * s[0] + s[1] * s[1] - 2.0 * s[0] * s[1] * cg - c,
    )


def _polish(tri: Triangle, s: Vec3) -> Vec3:
    """Newton steps on the three equations. They remove the digits that the quartic loses
    where numerator and denominator of u are both small."""
    ca, cb, cg = tri.cosines
    for _ in range(3):
        f1, f2, f3 = _law_of_cosines(tri, s)
        a, b = 2.0 * (s[1] - s[2] * ca), 2.0 * (s[2] - s[1] * ca)
        c, e = 2.0 * (s[0] - s[2] * cb), 2.0 * (s[2] - s[0] * cb)
        g, h = 2.0 * (s[0] - s[1] * cg), 2.0 * (s[1] - s[0] * cg)
        det = a * e * g + b * c * h
        if det == 0.0:
            break
        s = (
            s[0] - (b * h * f2 + a * e * f3 - e * h * f1) / det,
            s[1] - (e * g * f1 + b * c * f3 - b * g * f2) / det,
            s[2] - (c * h * f1 + a * g * f2 - a * c * f3) / det,
        )
    return s


def distances(tri: Triangle) -> list[Vec3]:
    """Every triple of positive distances (s1, s2, s3) from the camera to the points."""
    (a, b, c), (ca, cb, cg) = tri.sides, tri.cosines
    q, r = (a - c) / b, c / b
    found: list[Vec3] = []
    for v in real_roots(quartic(tri)):
        if not v > 0.0:
            continue
        span = 1.0 + v * v - 2.0 * v * cb
        numerator = (q - 1.0) * v * v - 2.0 * q * cb * v + 1.0 + q
        denominator = 2.0 * (cg - v * ca)
        if abs(denominator) > _SINGULAR:
            ratios = [numerator / denominator]
        else:
            half = math.sqrt(max(0.0, cg * cg - 1.0 + r * span))
            ratios = [cg - half, cg + half]
        for u in ratios:
            s1 = math.sqrt(b / span)
            s = _polish(tri, (s1, u * s1, v * s1))
            error = max(abs(x) for x in _law_of_cosines(tri, s))
            if not min(s) > 0.0 or not error <= _CONSISTENT * (a + b + c):
                continue
            near = [o for o in found if max(abs(s[k] - o[k]) for k in range(3)) <= _SAME * s[0]]
            if not near:
                found.append(s)
    return found


def _axes(p: list[Vec3]) -> Rotation:
    """Right-handed axes attached to a triangle, as columns: along the first side, in the
    plane, and along the normal."""
    x = _unit(_minus(p[1], p[0]))
    z = _unit(_cross(x, _minus(p[2], p[0])))
    y = _cross(z, x)
    return (x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2])


def p3p(points: list[Vec3], rays: list[Point]) -> list[Pose3]:
    """Every pose from which the three world points appear on the three rays, at most four.
    Empty when the points are collinear."""
    normal = _cross(_minus(points[1], points[0]), _minus(points[2], points[0]))
    tri = triangle(points, rays)
    longest = max(tri.sides)
    if _dot(normal, normal) <= _ROOT_NOISE * longest * longest:
        return []
    j = [_unit((x, y, 1.0)) for x, y in rays]
    world = _axes(points)
    poses: list[Pose3] = []
    for s in distances(tri):
        seen: list[Vec3] = [(k * f[0], k * f[1], k * f[2]) for k, f in zip(s, j, strict=True)]
        r = multiply(world, transpose(_axes(seen)))
        poses.append(Pose3(r, _minus(points[0], rotate(r, seen[0]))))
    return poses


# --- n points ---


@dataclass(frozen=True)
class ControlPoints:
    points: list[Vec3]  # the centroid and one point along every principal axis
    weights: list[Vector]  # barycentric coordinates of every point, summing to 1


def control_points(points: list[Vec3]) -> ControlPoints:
    """Four control points, or three when the points lie in a plane."""
    n = float(len(points))
    center = [0.0, 0.0, 0.0]
    for p in points:
        for k in range(3):
            center[k] += p[k]
    c: Vec3 = (center[0] / n, center[1] / n, center[2] / n)
    offsets = [_minus(p, c) for p in points]
    f = svd([list(d) for d in offsets])
    count = 2 if f.s[2] <= _FLAT * f.s[0] else 3
    axes: list[Vec3] = [(f.v[0][k], f.v[1][k], f.v[2][k]) for k in range(count)]
    size = [f.s[k] / math.sqrt(n) for k in range(count)]
    controls = [c]
    for a, m in zip(axes, size, strict=True):
        controls.append((c[0] + m * a[0], c[1] + m * a[1], c[2] + m * a[2]))
    weights: list[Vector] = []
    for d in offsets:
        w = [_dot(a, d) / m for a, m in zip(axes, size, strict=True)]
        rest = 1.0
        for x in w:
            rest -= x
        weights.append([rest, *w])
    return ControlPoints(controls, weights)


def control_system(control: ControlPoints, rays: list[Point]) -> Matrix:
    """Two homogeneous equations per point in the camera coordinates of the controls."""
    rows: Matrix = []
    for w, (x, y) in zip(control.weights, rays, strict=True):
        first: Vector = []
        second: Vector = []
        for a in w:
            first += [a, 0.0, -x * a]
            second += [0.0, a, -y * a]
        rows += [first, second]
    return rows


def _difference(v: Vector, a: int, b: int) -> Vec3:
    return (v[3 * a] - v[3 * b], v[3 * a + 1] - v[3 * b + 1], v[3 * a + 2] - v[3 * b + 2])


def _betas(control: ControlPoints, basis: list[Vector]) -> Vector | None:
    """Coefficients of the null vectors that give the controls their known mutual
    distances: linear in the products of coefficients, then Gauss-Newton."""
    count = len(control.points)
    pairs = [(a, b) for a in range(count) for b in range(a + 1, count)]
    d = [[_difference(v, a, b) for v in basis] for a, b in pairs]
    squared: Vector = []
    for a, b in pairs:
        side = _minus(control.points[a], control.points[b])
        squared.append(_dot(side, side))
    # The products with the first coefficient come first, so they are read off directly.
    products = [(i, j) for i in range(len(basis)) for j in range(i, len(basis))]
    if len(products) > len(pairs):
        return None
    rows = [[(1.0 if i == j else 2.0) * _dot(e[i], e[j]) for i, j in products] for e in d]
    upper, rhs = householder_qr(rows, squared)
    if min(abs(upper[k][k]) for k in range(len(products))) == 0.0:
        return None
    solution = solve_upper(upper, rhs)
    lead = math.sqrt(abs(solution[0]))
    if lead == 0.0:
        return None

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        beta = values[0]
        e: Vector = []
        jacobian: Matrix = []
        for difference, target in zip(d, squared, strict=True):
            x = y = z = 0.0
            for b, v in zip(beta, difference, strict=True):
                x += b * v[0]
                y += b * v[1]
                z += b * v[2]
            e.append(target - (x * x + y * y + z * z))
            jacobian.append([-2.0 * _dot((x, y, z), v) for v in difference])
        return e, [jacobian]

    start = [lead] + [solution[k] / lead for k in range(1, len(basis))]
    unit = [[1.0 if r == c else 0.0 for c in range(len(pairs))] for r in range(len(pairs))]
    return optimize([Variable(start, len(basis))], [Residual((0,), unit, evaluate)]).state[0]


def epnp(points: list[Vec3], rays: list[Point]) -> Pose3 | None:
    """Pose from n >= 5 points without an initial value and in time linear in n. Tries null
    spaces of one, two and three dimensions and keeps the smallest reprojection error."""
    if len(points) < MIN_EPNP:
        raise ValueError(f"epnp: at least {MIN_EPNP} points required")
    control = control_points(points)
    basis = null_space(control_system(control, rays), 3)
    best: Pose3 | None = None
    smallest = math.inf
    for size in (1, 2, 3):
        beta = _betas(control, basis[:size])
        if beta is None:
            continue
        x = [0.0] * len(basis[0])
        for b, v in zip(beta, basis, strict=False):
            for k in range(len(x)):
                x[k] += b * v[k]
        seen: list[Vec3] = []
        depth = 0.0
        for w in control.weights:
            p = [0.0, 0.0, 0.0]
            for j, a in enumerate(w):
                for k in range(3):
                    p[k] += a * x[3 * j + k]
            seen.append((p[0], p[1], p[2]))
            depth += p[2]
        if depth < 0.0:  # a null vector has no sign, but the points are in front
            seen = [(-p[0], -p[1], -p[2]) for p in seen]
        pose = rigid(align_points(seen, points, False))
        error = 0.0
        for point, (x_seen, y_seen) in zip(points, rays, strict=True):
            q = act_inverse(pose, point)
            if not q[2] > 0.0:
                error = math.inf
                break
            dx, dy = x_seen - q[0] / q[2], y_seen - q[1] / q[2]
            error += dx * dx + dy * dy
        if error < smallest:
            best, smallest = pose, error
    return best


# --- refinement and outliers ---


def refine_pose(
    camera: CameraConfig, points: list[Vec3], pixels: list[Point], start: Pose3
) -> Pose3:
    """The pose with the smallest sum of squared reprojection errors near `start`."""
    variables = [pose3_variable(start)] + [point3_variable(p, fixed=True) for p in points]
    residuals = [
        reprojection_residual(0, k + 1, camera, [*pixel]) for k, pixel in enumerate(pixels)
    ]
    return to_pose3(optimize(variables, residuals, Options(step_tolerance=1e-9)).state[0])


def pose_covariance(
    camera: CameraConfig, points: list[Vec3], pose: Pose3, sigma: float
) -> Matrix | None:
    """First-order covariance of (rho, phi) in the camera frame for pixel errors of standard
    deviation `sigma`. None when the points do not determine the pose."""
    information = zeros(6, 6)
    for point in points:
        for j in pose_jacobian(camera, act_inverse(pose, point)):
            for r in range(6):
                for c in range(6):
                    information[r][c] += j[r] * j[c] / (sigma * sigma)
    return None if cholesky(information) is None else spd_inverse(information)


def pixel_error(camera: CameraConfig, pose: Pose3, point: Vec3, pixel: Point) -> float:
    """Distance in the image between the pixel and the projected point (px)."""
    p = act_inverse(pose, point)
    if not p[2] > 0.0:
        return math.inf
    u, v = project(camera, p)
    return math.sqrt((pixel[0] - u) * (pixel[0] - u) + (pixel[1] - v) * (pixel[1] - v))


@dataclass(frozen=True)
class CameraPose:
    minimal: Pose3  # the three-point solution with the largest consensus set
    refined: Pose3  # after minimizing the reprojection error of `inliers`
    inliers: tuple[int, ...]
    trials: tuple[Trial, ...]


def estimate_pose(
    camera: CameraConfig,
    points: list[Vec3],
    pixels: list[Point],
    threshold: float,
    rng: Rng,
    confidence: float = 0.99,
    max_trials: int = 1000,
) -> CameraPose | None:
    """RANSAC over three-point samples, then refinement on the consensus set. The inliers
    are determined again with the refined pose until the set is stable. `threshold` is in
    pixels. None when no sample is supported by four points."""
    rays: list[Point] = []
    for u, v in pixels:
        x, y, _ = back_project(camera, u, v)
        rays.append((x, y))

    def fit(sample: tuple[int, ...]) -> list[Pose3]:
        return p3p([points[i] for i in sample], [rays[i] for i in sample])

    found = ransac(
        len(points), SAMPLE_SIZE, fit,
        lambda pose, i: pixel_error(camera, pose, points[i], pixels[i]),
        threshold, rng, confidence, max_trials,
    )  # fmt: skip
    # Every sample is fitted exactly by its own three points, which confirms nothing.
    if found is None or len(found.inliers) <= SAMPLE_SIZE:
        return None
    refined, inliers = found.model, found.inliers
    for _ in range(_MAX_REESTIMATIONS):
        refined = refine_pose(
            camera, [points[i] for i in inliers], [pixels[i] for i in inliers], refined
        )
        again = tuple(
            i for i in range(len(points))
            if pixel_error(camera, refined, points[i], pixels[i]) <= threshold
        )  # fmt: skip
        if again == inliers or len(again) <= SAMPLE_SIZE:
            break
        inliers = again
    return CameraPose(found.model, refined, inliers, found.trials)
