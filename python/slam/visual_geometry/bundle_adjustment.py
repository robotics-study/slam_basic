"""Camera poses and points that together explain all images best, the page "Bundle
Adjustment".

Minimizes the reprojection error of every observation over all poses and points (Triggs,
McLauchlan, Hartley & Fitzgibbon, Bundle Adjustment - A Modern Synthesis, 2000). A point is
seen by a few cameras and never interacts with another point, so the points are eliminated
first and only a system between the cameras is left. C++ mirror:
slam/visual_geometry/bundle_adjustment.hpp.
"""

from __future__ import annotations

from collections.abc import Collection
from dataclasses import dataclass

from ..core.factors import pose3_variable, to_pose3
from ..core.least_squares import (
    Matrix,
    Options,
    Residual,
    Result,
    System,
    Variable,
    Vector,
    WeightFn,
    build_system,
    optimize,
    zeros,
)
from ..core.linalg import matmul, spd_inverse, transposed
from ..core.reprojection import point3_variable, reprojection_residual, to_vec3
from ..core.robust_loss import huber as huber_weight
from ..core.se3 import rotate, skew, transpose
from ..core.types import CameraConfig, Pose3, Vec3


@dataclass(frozen=True)
class Observation:
    pose: int
    point: int
    pixel: tuple[float, ...]  # (u, v), or (u, v, u_right) for a stereo pair


@dataclass(frozen=True)
class Bundle:
    """Variables of the problem: poses are T_world_camera."""

    poses: list[Pose3]
    points: list[Vec3]


@dataclass(frozen=True)
class BundleResult:
    bundle: Bundle
    result: Result  # variable i is pose i, variable len(poses) + j is point j


def huber_weights(width: float) -> WeightFn:
    """rho'(chi2) of the Huber loss for every observation. It is quadratic up to
    |e| = width and linear beyond (Huber, Ann. Math. Stat. 35(1), 1964)."""
    return lambda _, chi2: [huber_weight(c, width * width) for c in chi2]


def _problem(
    camera: CameraConfig,
    start: Bundle,
    observations: list[Observation],
    fixed_poses: Collection[int],
    sigma: float,
) -> tuple[list[Variable], list[Residual]]:
    count = len(start.poses)
    seen = {o.point for o in observations}
    variables = [pose3_variable(p, i in fixed_poses) for i, p in enumerate(start.poses)]
    # A point in no image has a zero block, which makes the whole system singular.
    variables += [point3_variable(x, j not in seen) for j, x in enumerate(start.points)]
    residuals = [
        reprojection_residual(o.pose, count + o.point, camera, [*o.pixel], sigma)
        for o in observations
    ]
    return variables, residuals


def bundle_at(count: int, state: list[Vector]) -> Bundle:
    """The first `count` blocks of a state are poses, the others points."""
    return Bundle([to_pose3(v) for v in state[:count]], [to_vec3(v) for v in state[count:]])


def points_first(count: int, free: list[int]) -> list[int]:
    """The free variables, points before the `count` poses: the elimination order that
    leaves the system between the cameras for the end."""
    return [v for v in free if v >= count] + [v for v in free if v < count]


def bundle_adjust(
    camera: CameraConfig,
    start: Bundle,
    observations: list[Observation],
    fixed_poses: Collection[int] = (0,),
    sigma: float = 1.0,
    huber: float | None = None,
    max_iterations: int = 50,
    step_tolerance: float = 1e-6,
) -> BundleResult:
    """Levenberg-Marquardt over all poses that are not fixed and over all points. A point
    seen only by one camera has no depth without a stereo observation, and the damping then
    limits its motion along the ray. A point without observations stays where it is. `huber`
    is a width in standard deviations."""
    variables, residuals = _problem(camera, start, observations, fixed_poses, sigma)
    free = [k for k, v in enumerate(variables) if not v.fixed]
    options = Options(
        max_iterations=max_iterations, step_tolerance=step_tolerance,
        order=points_first(len(start.poses), free),
    )  # fmt: skip
    result = optimize(
        variables, residuals, options, None if huber is None else huber_weights(huber)
    )
    return BundleResult(bundle_at(len(start.poses), result.state), result)


def normal_equations(
    camera: CameraConfig,
    at: Bundle,
    observations: list[Observation],
    fixed_poses: Collection[int] = (0,),
    sigma: float = 1.0,
) -> System:
    variables, residuals = _problem(camera, at, observations, fixed_poses, sigma)
    return build_system(variables, residuals, [v.value for v in variables])


# --- the system between the cameras ---


@dataclass(frozen=True)
class ReducedSystem:
    """S d = -rhs over the free poses, in the order of `poses`, and what recovers the
    points: d_j = -V_j^-1 (b_j + W_j^T d)."""

    poses: list[int]
    s: Matrix
    rhs: Vector


def reduced_system(system: System, count: int) -> ReducedSystem:
    """The Schur complement of the point blocks, S = U - sum_j W_j V_j^-1 W_j^T. Two
    cameras are joined in S exactly when they share a point."""
    poses = [v for v in system.free if v < count]
    row = {v: 6 * k for k, v in enumerate(poses)}
    s = zeros(6 * len(poses), 6 * len(poses))
    rhs = [0.0] * len(s)
    for v in poses:
        for r in range(6):
            rhs[row[v] + r] = system.b[v][r]
            for c in range(6):
                s[row[v] + r][row[v] + c] = system.blocks[(v, v)][r][c]
    seen: dict[int, list[int]] = {}
    for i, j in system.pairs():
        seen.setdefault(j, []).append(i)
    for j in sorted(seen):
        inverse = spd_inverse(system.blocks[(j, j)])
        for a in seen[j]:
            gain = matmul(system.blocks[(a, j)], inverse)
            for r in range(6):
                for k in range(3):
                    rhs[row[a] + r] -= gain[r][k] * system.b[j][k]
            for b in seen[j]:
                block = matmul(gain, transposed(system.blocks[(b, j)]))
                for r in range(6):
                    for c in range(6):
                        s[row[a] + r][row[b] + c] -= block[r][c]
    return ReducedSystem(poses, s, rhs)


# --- gauge ---


def gauge_directions(bundle: Bundle) -> list[list[Vector]]:
    """The seven changes that no image shows: three translations, three rotations and the
    scale of the world. Each lists one increment per variable. With stereo observations or
    a known distance the last one is visible."""
    axes: list[Vec3] = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
    zero: Vec3 = (0.0, 0.0, 0.0)
    out: list[list[Vector]] = []
    for shift, turn, scale in (
        [(a, zero, 0.0) for a in axes] + [(zero, a, 0.0) for a in axes] + [(zero, zero, 1.0)]
    ):
        def moved(p: Vec3, shift: Vec3 = shift, turn: Vec3 = turn, scale: float = scale) -> Vec3:
            x, y, z = rotate(skew(turn), p)
            return (
                x + shift[0] + scale * p[0], y + shift[1] + scale * p[1],
                z + shift[2] + scale * p[2],
            )  # fmt: skip

        blocks: list[Vector] = []
        for pose in bundle.poses:
            back = transpose(pose.r)
            blocks.append([*rotate(back, moved(pose.t)), *rotate(back, turn)])
        blocks += [[*moved(p)] for p in bundle.points]
        out.append(blocks)
    return out
