"""Benchmark metrics — the language-neutral scoring contract (core, not demos).

Every demo reports these through run_finished; the definitions here ARE the spec
(C++ mirrors them operation for operation):

- ate_rmse      sqrt(mean_t || p_hat(t) - p_gt(t) ||^2) over ALL steps t = 0..T
                (position only, meters).
- rpe_rmse      relative pose error: for every step t >= 1 the robot-frame twist
                difference e_t = pose_minus(est_{t-1}, est_t) - pose_minus(gt_{t-1}, gt_t)
                (componentwise, dtheta wrapped), and sqrt(mean ||e_t||^2) with the FIXED norm
                sqrt(dx^2 + dy^2 + dtheta^2) — meters and radians share one norm by
                convention, so this number is a convention too: compare across
                algorithms/languages, not against other tools.
- map_iou       occupied-cell IoU between the estimate's log-odds grid (occupied
                iff l > 0; unknown stays at its prior) and the ground-truth grid,
                over every cell of the (identically shaped — enforced here) raster.
                Both-empty is defined as 1.0.
- landmark_rmse sqrt(mean over ids present in BOTH estimate and ground truth of
                ||(ex, ey) - (gx, gy)||^2); omitted when either side has none.

The functions below `evaluate` are not part of that bundle. They evaluate a trajectory
whose reference frame is not fixed by the sensors (alignment), keep translation and
rotation apart (relative errors over a distance), and test a covariance (NEES).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import pose_minus, wrap
from .least_squares import Matrix, Vector, cholesky, solve_lower
from .stats import chi2_quantile
from .types import Episode, EstimateResult, LandmarkEstimate, LogOddsGrid, Pose, ScanGrid


def ate_rmse(poses: list[Pose], gts: list[Pose]) -> float:
    """Absolute trajectory error (position only) over the common index range."""
    assert len(poses) == len(gts), "ATE needs one estimate per ground-truth step"
    total = 0.0
    for est, gt in zip(poses, gts, strict=True):
        dx = est.x - gt.x
        dy = est.y - gt.y
        total += dx * dx + dy * dy
    return math.sqrt(total / len(poses))


def rpe_rmse(poses: list[Pose], gts: list[Pose]) -> float:
    """Relative pose error over consecutive steps (fixed twist-norm convention)."""
    assert len(poses) == len(gts), "RPE needs one estimate per ground-truth step"
    if len(poses) < 2:
        return 0.0
    total = 0.0
    for t in range(1, len(poses)):
        e_hat = pose_minus(poses[t - 1], poses[t])
        e_gt = pose_minus(gts[t - 1], gts[t])
        dx = e_hat.dx - e_gt.dx
        dy = e_hat.dy - e_gt.dy
        dt = wrap(e_hat.dtheta - e_gt.dtheta)
        total += dx * dx + dy * dy + dt * dt
    return math.sqrt(total / (len(poses) - 1))


def map_iou(est: LogOddsGrid, gt: ScanGrid) -> float:
    """Occupied-cell IoU over the shared raster (see module docstring). The estimate
    must cover exactly the ground-truth raster (same shape/resolution/origin) — a
    mapping estimator builds its grid ON the scenario raster by construction."""
    est_arr = np.asarray(est.log_odds)
    gt_occ = ~gt.free_mask()
    if (
        est.resolution != gt.resolution
        or est.origin != gt.origin
        or est_arr.shape != gt_occ.shape
    ):
        raise ValueError("map_iou: estimate grid must share the ground-truth raster")
    est_occ = est_arr > 0.0
    inter = int(np.count_nonzero(est_occ & gt_occ))
    union = int(np.count_nonzero(est_occ | gt_occ))
    if union == 0:
        return 1.0
    return inter / union


def landmark_rmse(
    estimated: list[LandmarkEstimate], gts: list[tuple[float, float]]
) -> float | None:
    """Position RMSE over ids present on both sides; None when nothing matches."""
    gt_by_id = dict(enumerate(gts))
    total = 0.0
    n = 0
    for e in estimated:
        if e.id in gt_by_id:
            gx, gy = gt_by_id[e.id]
            dx = e.x - gx
            dy = e.y - gy
            total += dx * dx + dy * dy
            n += 1
    if n == 0:
        return None
    return math.sqrt(total / n)


def evaluate(result: EstimateResult, episode: Episode) -> dict[str, float]:
    """The run's metric bundle (keys are sorted only at trace emission)."""
    gts = [s.gt for s in episode.steps]
    metrics: dict[str, float] = {
        "ate_rmse": ate_rmse(list(result.poses), gts),
        "rpe_rmse": rpe_rmse(list(result.poses), gts),
    }
    if result.grid is not None:
        metrics["map_iou"] = map_iou(result.grid, episode.grid)
    if result.landmarks is not None and episode.landmarks is not None:
        lm = landmark_rmse(list(result.landmarks), list(episode.landmarks))
        if lm is not None:
            metrics["landmark_rmse"] = lm
    return metrics


@dataclass(frozen=True)
class Similarity:
    """x -> scale R(theta) x + (x, y)."""

    scale: float
    theta: float
    x: float
    y: float


def align(poses: list[Pose], gts: list[Pose], with_scale: bool = False) -> Similarity:
    """The transformation of the estimate that minimizes the summed squared distance of the
    positions: the planar case of Umeyama (TPAMI 1991). Without distinct positions every
    rotation is optimal, and the identity is returned."""
    if len(poses) != len(gts) or not poses:
        raise ValueError("alignment needs one estimate per ground-truth step")
    n = len(poses)
    mean = [0.0, 0.0, 0.0, 0.0]
    for p, q in zip(poses, gts, strict=True):
        for k, value in enumerate((p.x, p.y, q.x, q.y)):
            mean[k] += value / n
    along = across = spread = 0.0
    for p, q in zip(poses, gts, strict=True):
        px, py, qx, qy = p.x - mean[0], p.y - mean[1], q.x - mean[2], q.y - mean[3]
        along += px * qx + py * qy
        across += px * qy - py * qx
        spread += px * px + py * py
    length = math.sqrt(along * along + across * across)
    theta = math.atan2(across, along) if length > 0.0 else 0.0
    scale = length / spread if with_scale and length > 0.0 else 1.0
    c, s = scale * math.cos(theta), scale * math.sin(theta)
    return Similarity(
        scale,
        theta,
        mean[2] - (c * mean[0] - s * mean[1]),
        mean[3] - (s * mean[0] + c * mean[1]),
    )


def transformed(t: Similarity, p: Pose) -> Pose:
    c, s = t.scale * math.cos(t.theta), t.scale * math.sin(t.theta)
    return Pose(c * p.x - s * p.y + t.x, s * p.x + c * p.y + t.y, wrap(p.theta + t.theta))


def aligned_ate_rmse(poses: list[Pose], gts: list[Pose], with_scale: bool = False) -> float:
    """Absolute trajectory error after the best alignment of the whole trajectory."""
    t = align(poses, gts, with_scale)
    return ate_rmse([transformed(t, p) for p in poses], gts)


@dataclass(frozen=True)
class RelativeError:
    """RMSE of the translation (m) and of the rotation (rad) over ``pairs`` sub-trajectories."""

    translation: float
    rotation: float
    pairs: int


def relative_error(poses: list[Pose], gts: list[Pose], distance: float) -> RelativeError:
    """Errors of the relative poses over sub-trajectories in which the ground truth travels
    ``distance`` meters (Zhang & Scaramuzza, IROS 2018). Every pose starts one."""
    if len(poses) != len(gts):
        raise ValueError("relative errors need one estimate per ground-truth step")
    traveled = [0.0]
    for a, b in zip(gts, gts[1:], strict=False):
        dx, dy = b.x - a.x, b.y - a.y
        traveled.append(traveled[-1] + math.sqrt(dx * dx + dy * dy))
    square = angle = 0.0
    pairs = 0
    end = 0
    for start in range(len(gts)):
        # Equal steps add up to the distance only within rounding.
        while end < len(gts) and traveled[end] - traveled[start] < distance - 1e-9:
            end += 1
        if end == len(gts):
            break
        moved = pose_minus(poses[start], poses[end])
        truth = pose_minus(gts[start], gts[end])
        dx, dy = moved.dx - truth.dx, moved.dy - truth.dy
        turn = wrap(moved.dtheta - truth.dtheta)
        square += dx * dx + dy * dy
        angle += turn * turn
        pairs += 1
    if pairs == 0:
        raise ValueError(f"the trajectory is shorter than {distance} m")
    return RelativeError(math.sqrt(square / pairs), math.sqrt(angle / pairs), pairs)


def nees(error: Vector, covariance: Matrix) -> float:
    """Normalized estimation error squared, e^T P^-1 e."""
    low = cholesky(covariance)
    if low is None:
        raise ValueError("NEES needs a positive definite covariance")
    total = 0.0
    for w in solve_lower(low, error):
        total += w * w
    return total


def nees_bounds(dof: int, runs: int, confidence: float = 0.95) -> tuple[float, float]:
    """Two-sided interval that holds the mean NEES of ``runs`` independent runs of a
    consistent estimator with probability ``confidence``."""
    tail = 0.5 * (1.0 - confidence)
    total = dof * runs
    return chi2_quantile(tail, total) / runs, chi2_quantile(1.0 - tail, total) / runs
