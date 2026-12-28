"""The relative pose of two cameras from matched points, the page "Epipolar Geometry".

A point with normalized images p and q satisfies q^T E p = 0 with E = [t]_x R, where
(R, t) maps coordinates of the first camera to the second (Longuet-Higgins, Nature 293,
1981). E is estimated linearly from eight pairs after normalization (Hartley, PAMI 19(6),
1997), split into four poses, and refined on the Sampson distance. The length of t cannot
be observed, so every returned translation is a unit vector.
C++ mirror: slam/visual_geometry/epipolar_geometry.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.factors import to_pose3
from ..core.least_squares import Matrix, Options, Residual, Variable, Vector, optimize
from ..core.linalg import (
    determinant,
    flat3,
    matmul,
    null_vector,
    rows3,
    singular_values,
    svd,
    transposed,
)
from ..core.ransac import Trial, ransac
from ..core.rng import Rng
from ..core.se3 import multiply, rotate, skew, so3_exp, transpose
from ..core.types import Point, Pose3, Vec3
from .dlt import Mat3, normalized, normalizing_transform, similarity_matrix, unit_norm
from .triangulation import in_front_of_both

SAMPLE_SIZE = 8
_MAX_REESTIMATIONS = 5
_AXES: tuple[Vec3, Vec3, Vec3] = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def essential_from_pose(second_from_first: Pose3) -> Mat3:
    return multiply(skew(second_from_first.t), second_from_first.r)


def epipolar_line(e: Mat3, p: Point) -> Vec3:
    """(a, b, c) of the line a x + b y + c = 0 in the second image on which the match of p
    lies. For the line in the first image pass the transpose of e and q."""
    return rotate(e, (p[0], p[1], 1.0))


def sampson_distance(e: Mat3, p: Point, q: Point) -> float:
    """First-order distance of the pair from the nearest pair that satisfies the epipolar
    constraint, in the units of p and q. Signed."""
    a, b = epipolar_line(e, p), epipolar_line(transpose(e), q)
    n = q[0] * a[0] + q[1] * a[1] + a[2]
    s = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1]
    return 0.0 if s == 0.0 else n / math.sqrt(s)


# --- the eight-point algorithm ---


def constraint_rows(p: list[Point], q: list[Point]) -> Matrix:
    """One row per pair: q^T E p = 0 as a linear equation in the entries of E, row-major."""
    return [
        [u * x, u * y, u, v * x, v * y, v, x, y, 1.0]
        for (x, y), (u, v) in zip(p, q, strict=True)
    ]


def constraint_singular_values(p: list[Point], q: list[Point]) -> Vector:
    """Singular values of the normalized system. One of the nine is small when the pairs
    determine E. Three are small when the points lie in a plane or the camera only turned."""
    a = normalized(p, normalizing_transform(p))
    b = normalized(q, normalizing_transform(q))
    return singular_values(constraint_rows(a, b))


def with_singular_values(m: Mat3, s: Vector) -> Mat3:
    """The same singular vectors with other singular values."""
    f = svd(rows3(m))
    scaled = [[f.u[r][c] * s[c] for c in range(3)] for r in range(3)]
    return flat3(matmul(scaled, transposed(f.v)))


def fundamental_matrix(p: list[Point], q: list[Point]) -> Mat3:
    """F with q^T F p = 0 and rank 2 from at least eight pairs of pixels; unit norm."""
    tp, tq = normalizing_transform(p), normalizing_transform(q)
    f = null_vector(constraint_rows(normalized(p, tp), normalized(q, tq)))
    full: Mat3 = (f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8])
    s = svd(rows3(full)).s
    rank2 = with_singular_values(full, [s[0], s[1], 0.0])
    return unit_norm(
        multiply(multiply(transpose(similarity_matrix(tq)), rank2), similarity_matrix(tp))
    )


def essential_matrix(p: list[Point], q: list[Point]) -> Mat3:
    """The fundamental matrix of normalized image points, moved to the nearest matrix with
    singular values (1, 1, 0), which are those of [t]_x R for a unit t."""
    return with_singular_values(fundamental_matrix(p, q), [1.0, 1.0, 0.0])


# --- poses from E ---


def decompose(e: Mat3) -> list[Pose3]:
    """The four (R, t) with [t]_x R = +-E and |t| = 1: two rotations, two directions."""
    f = svd(rows3(e))
    u, vt = flat3(f.u), flat3(transposed(f.v))
    w: Mat3 = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    if determinant(u) * determinant(vt) < 0.0:
        # E and -E are the same constraint, and negating W makes the product a rotation.
        w = (0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0)
    poses: list[Pose3] = []
    for turn in (w, transpose(w)):
        r = multiply(multiply(u, turn), vt)
        poses.append(Pose3(r, (u[2], u[5], u[8])))
        poses.append(Pose3(r, (-u[2], -u[5], -u[8])))
    return poses


def points_in_front(poses: list[Pose3], p: list[Point], q: list[Point]) -> list[int]:
    """For every pose, the number of pairs with positive depth in both cameras."""
    return [
        sum(1 for a, b in zip(p, q, strict=True) if in_front_of_both(pose, a, b))
        for pose in poses
    ]


# --- refinement ---


def _tangent_basis(t: Vec3) -> tuple[Vec3, Vec3]:
    """Two unit vectors that span the plane orthogonal to the unit vector t."""
    size = [abs(x) for x in t]
    x, y, z = rotate(skew(_AXES[size.index(min(size))]), t)
    n = math.sqrt(x * x + y * y + z * z)
    b = (x / n, y / n, z / n)
    return b, rotate(skew(t), b)


def _retract(value: Vector, delta: Vector) -> Vector:
    """R Exp(phi), and t moved along the unit sphere: five degrees of freedom."""
    pose = to_pose3(value)
    r = multiply(pose.r, so3_exp((delta[0], delta[1], delta[2])))
    b1, b2 = _tangent_basis(pose.t)
    x, y, z = (pose.t[k] + delta[3] * b1[k] + delta[4] * b2[k] for k in range(3))
    n = math.sqrt(x * x + y * y + z * z)
    return [*r, x / n, y / n, z / n]


def _sampson_residual(p: Point, q: Point) -> Residual:
    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        pose = to_pose3(values[0])
        e = essential_from_pose(pose)
        a, b = epipolar_line(e, p), epipolar_line(transpose(e), q)
        n = q[0] * a[0] + q[1] * a[1] + a[2]
        s2 = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1]
        if s2 == 0.0:
            return [0.0], [[[0.0] * 5]]
        s = math.sqrt(s2)
        changes = [multiply(e, skew(axis)) for axis in _AXES]
        changes += [multiply(skew(axis), pose.r) for axis in _tangent_basis(pose.t)]
        row: Vector = []
        for de in changes:
            da, db = epipolar_line(de, p), epipolar_line(transpose(de), q)
            dn = q[0] * da[0] + q[1] * da[1] + da[2]
            ds = (a[0] * da[0] + a[1] * da[1] + b[0] * db[0] + b[1] * db[1]) / s
            row.append((dn - n * ds / s) / s)
        return [n / s], [[row]]

    return Residual((0,), [[1.0]], evaluate)


def refine_pose(start: Pose3, p: list[Point], q: list[Point]) -> Pose3:
    """Minimizes the sum of squared Sampson distances over R and the direction of t."""
    variable = Variable([*start.r, *start.t], 5, _retract)
    residuals = [_sampson_residual(a, b) for a, b in zip(p, q, strict=True)]
    return to_pose3(optimize([variable], residuals, Options(step_tolerance=1e-9)).state[0])


# --- the whole estimate ---


@dataclass(frozen=True)
class RelativePose:
    linear: Pose3  # from the eight-point algorithm on the consensus set of RANSAC
    refined: Pose3  # after minimizing the Sampson distance of `inliers`
    inliers: tuple[int, ...]
    in_front: tuple[int, ...]  # support of the four candidates in the consensus set
    trials: tuple[Trial, ...]


def estimate_relative_pose(
    p: list[Point],
    q: list[Point],
    threshold: float,
    rng: Rng,
    confidence: float = 0.99,
    max_trials: int = 1000,
) -> RelativePose | None:
    """RANSAC over eight-point samples, a linear fit to the consensus set, the choice among
    the four poses, and refinement. A model from eight noisy pairs misses many good ones,
    so the inliers are determined again with the refined pose until the set is stable
    (Hartley & Zisserman, Alg. 4.6). Points are normalized image coordinates, and so is the
    threshold. None when no sample is supported by eight pairs."""

    def fit(sample: tuple[int, ...]) -> list[Mat3]:
        return [essential_matrix([p[i] for i in sample], [q[i] for i in sample])]

    found = ransac(
        len(p), SAMPLE_SIZE, fit, lambda e, i: abs(sampson_distance(e, p[i], q[i])),
        threshold, rng, confidence, max_trials,
    )  # fmt: skip
    if found is None:
        return None
    a, b = [p[i] for i in found.inliers], [q[i] for i in found.inliers]
    poses = decompose(essential_matrix(a, b))
    counts = points_in_front(poses, a, b)
    linear = refined = poses[counts.index(max(counts))]
    inliers = found.inliers
    for _ in range(_MAX_REESTIMATIONS):
        refined = refine_pose(refined, [p[i] for i in inliers], [q[i] for i in inliers])
        e = essential_from_pose(refined)
        again = tuple(
            i for i in range(len(p)) if abs(sampson_distance(e, p[i], q[i])) <= threshold
        )
        if again == inliers or len(again) < SAMPLE_SIZE:
            break
        inliers = again
    return RelativePose(linear, refined, inliers, tuple(counts), found.trials)
