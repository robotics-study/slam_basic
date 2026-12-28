"""core/metrics tests: alignment that undoes any similarity transformation and is optimal,
relative errors that do not depend on the frame, and the distribution of the NEES. The C++
mirror pins the same doubles."""

import math

import numpy as np
import pytest

from slam.core.geometry import pose_compose
from slam.core.metrics import (
    Similarity,
    align,
    aligned_ate_rmse,
    ate_rmse,
    landmark_rmse,
    map_iou,
    nees,
    nees_bounds,
    relative_error,
    rpe_rmse,
    transformed,
)
from slam.core.rng import Rng
from slam.core.types import LandmarkEstimate, LogOddsGrid, Pose, Twist
from slam.maps.occupancy_grid import OccupancyGrid2D


def drive(steps: int = 40) -> list[Pose]:
    poses = [Pose(1.0, 2.0, 0.3)]
    for k in range(steps):
        poses.append(pose_compose(poses[-1], Twist(0.5, 0.0, 0.1 if k % 8 < 4 else -0.05)))
    return poses


def noisy(poses: list[Pose], seed: int = 4) -> list[Pose]:
    rng = Rng(seed)
    return [
        Pose(p.x + rng.gaussian(0.0, 0.1), p.y + rng.gaussian(0.0, 0.1), p.theta) for p in poses
    ]


def kinked(at: int, angle: float) -> tuple[list[Pose], list[Pose]]:
    """A straight drive of 20 m, and an estimate with one heading error before step ``at``."""
    truth = [Pose(0.5 * k, 0.0, 0.0) for k in range(41)]
    moves = [Twist(0.5, 0.0, 0.0)] * 40
    estimate = [truth[0]]
    for k, move in enumerate(moves):
        if k == at:
            last = estimate[-1]
            estimate[-1] = Pose(last.x, last.y, last.theta + angle)
        estimate.append(pose_compose(estimate[-1], move))
    return estimate, truth


def test_alignment_undoes_a_similarity_transformation() -> None:
    truth = drive()
    moved = [transformed(Similarity(0.5, 2.0, 3.0, -4.0), p) for p in truth]
    found = align(moved, truth, with_scale=True)
    assert found.scale == pytest.approx(2.0)
    assert found.theta == pytest.approx(-2.0)
    back = [transformed(found, p) for p in moved]
    assert ate_rmse(back, truth) < 1e-12
    assert max(abs(p.theta - q.theta) for p, q in zip(back, truth, strict=True)) < 1e-12
    assert aligned_ate_rmse(moved, truth) > 1.0


@pytest.mark.parametrize("with_scale", [False, True])
def test_no_nearby_transformation_is_better(with_scale: bool) -> None:
    truth = drive()
    estimate = noisy(truth)
    best = align(estimate, truth, with_scale)
    lowest = aligned_ate_rmse(estimate, truth, with_scale)
    assert lowest <= ate_rmse(estimate, truth)
    for d_scale, d_theta, dx, dy in [
        (1e-3, 0, 0, 0), (-1e-3, 0, 0, 0), (0, 1e-3, 0, 0), (0, -1e-3, 0, 0),
        (0, 0, 1e-3, 0), (0, 0, 0, -1e-3),
    ]:  # fmt: skip
        if d_scale and not with_scale:
            continue
        other = Similarity(
            best.scale + d_scale, best.theta + d_theta, best.x + dx, best.y + dy
        )
        assert ate_rmse([transformed(other, p) for p in estimate], truth) > lowest


def test_the_alignment_excludes_reflections() -> None:
    """A mirrored trajectory cannot be aligned by a rotation."""
    truth = drive()
    mirrored = [Pose(p.x, -p.y, -p.theta) for p in truth]
    assert aligned_ate_rmse(mirrored, truth) > 0.5


def test_a_robot_that_does_not_move_has_no_defined_rotation() -> None:
    still = [Pose(1.0, 1.0, 0.0)] * 3
    found = align(still, [Pose(4.0, 5.0, 1.0)] * 3, with_scale=True)
    assert (found.scale, found.theta, found.x, found.y) == (1.0, 0.0, 3.0, 4.0)


def test_the_ate_of_one_heading_error_depends_on_where_it_occurs() -> None:
    angle = math.radians(2.0)
    for at, start in [(0, 0.0), (20, 10.0), (36, 18.0)]:
        estimate, truth = kinked(at, angle)
        # sqrt(1/L * integral of (angle (s - start))^2) over the 20 m.
        expected = angle * math.sqrt((20.0 - start) ** 3 / 60.0)
        assert ate_rmse(estimate, truth) == pytest.approx(expected, abs=0.004)
    first, truth = kinked(0, angle)
    assert aligned_ate_rmse(first, truth) < 1e-12


def test_relative_errors_do_not_depend_on_the_frame() -> None:
    estimate, truth = kinked(20, 0.05)
    before = relative_error(estimate, truth, 5.0)
    moved = [transformed(Similarity(1.0, 1.0, 7.0, -3.0), p) for p in estimate]
    after = relative_error(moved, truth, 5.0)
    assert after.translation == pytest.approx(before.translation)
    assert after.rotation == pytest.approx(before.rotation)
    assert before.pairs == 31
    # The heading error lies inside 10 of the 31 windows of 10 steps: the pose at step 20
    # already carries it, so windows that start at 10 to 19 contain it.
    assert before.rotation == pytest.approx(0.05 * math.sqrt(10 / 31))


def test_the_relative_rotation_is_wrapped() -> None:
    truth = [Pose(0.0, 0.0, 0.0), Pose(1.0, 0.0, 3.1)]
    estimate = [Pose(0.0, 0.0, 0.0), Pose(1.0, 0.0, -3.1)]
    assert relative_error(estimate, truth, 1.0).rotation == pytest.approx(2 * math.pi - 6.2)


def test_invalid_trajectories_are_rejected() -> None:
    truth = drive(3)
    with pytest.raises(ValueError, match="one estimate per"):
        align(truth[:-1], truth)
    with pytest.raises(ValueError, match="one estimate per"):
        align([], [])
    with pytest.raises(ValueError, match="one estimate per"):
        relative_error(truth[:-1], truth, 1.0)
    with pytest.raises(ValueError, match="shorter than"):
        relative_error(truth, truth, 10.0)


def test_nees_follows_the_chi_square_distribution() -> None:
    """e = L w with a standard normal w has covariance L L^T, so its NEES is |w|^2."""
    low = np.array([[0.2, 0.0, 0.0], [0.1, 0.3, 0.0], [-0.02, 0.01, 0.05]])
    covariance = (low @ low.T).tolist()
    rng = Rng(9)
    values = []
    for _ in range(400):
        w = np.array([rng.gaussian() for _ in range(3)])
        values.append(nees((low @ w).tolist(), covariance))
        assert values[-1] == pytest.approx(float(w @ w), rel=1e-9)
    lo, hi = nees_bounds(3, 400)
    assert lo < sum(values) / 400 < hi
    with pytest.raises(ValueError, match="positive definite"):
        nees([1.0, 1.0], [[1.0, 1.0], [1.0, 1.0]])


def test_nees_bounds_narrow_around_the_dimension() -> None:
    wide, narrow = nees_bounds(3, 1), nees_bounds(3, 1000)
    assert wide == (pytest.approx(0.2158, abs=1e-4), pytest.approx(9.3484, abs=1e-4))
    assert wide[0] < narrow[0] < 3.0 < narrow[1] < wide[1]
    assert nees_bounds(3, 50) == (pytest.approx(2.3597, abs=1e-4), pytest.approx(3.7160, abs=1e-4))


def test_the_metrics_of_the_tables() -> None:
    truth = drive(4)
    shifted = [Pose(p.x + 3.0, p.y + 4.0, p.theta) for p in truth]
    assert ate_rmse(shifted, truth) == pytest.approx(5.0)
    assert rpe_rmse(shifted, truth) == pytest.approx(0.0, abs=1e-12)
    assert rpe_rmse(truth[:1], truth[:1]) == 0.0
    # Turns of +3.1 and -3.1 rad differ by 2 pi - 6.2, not by 6.2.
    start = Pose(0.0, 0.0, 0.0)
    turns = [start, Pose(0.0, 0.0, 3.1)], [start, Pose(0.0, 0.0, -3.1)]
    assert rpe_rmse(*turns) == pytest.approx(2.0 * math.pi - 6.2)
    seen = [LandmarkEstimate(0, 1.0, 1.0, 0.1, 0.1), LandmarkEstimate(9, 0.0, 0.0, 0.1, 0.1)]
    assert landmark_rmse(seen, [(1.0, 3.0)]) == 2.0
    assert landmark_rmse(seen[1:], [(1.0, 3.0)]) is None


def test_map_iou_of_a_thin_wall_shifted_by_one_cell_is_zero() -> None:
    pixels = np.full((4, 6), 255, dtype=np.uint8)
    pixels[:, 2] = 0
    grid = OccupancyGrid2D(pixels, 0.25, (0.0, 0.0))

    def estimate(column: int) -> LogOddsGrid:
        rows = [[1.0 if c == column else -1.0 for c in range(6)] for _ in range(4)]
        return LogOddsGrid(resolution=0.25, origin=(0.0, 0.0), log_odds=rows)

    assert map_iou(estimate(2), grid) == 1.0
    assert map_iou(estimate(3), grid) == 0.0
    empty = OccupancyGrid2D(np.full((4, 6), 255, dtype=np.uint8), 0.25, (0.0, 0.0))
    assert map_iou(estimate(7), empty) == 1.0
    with pytest.raises(ValueError, match="raster"):
        map_iou(LogOddsGrid(resolution=0.5, origin=(0.0, 0.0), log_odds=[[0.0]]), grid)


def test_pinned_values() -> None:
    truth = drive()
    estimate = noisy(truth)
    found = align(estimate, truth, with_scale=True)
    assert (found.scale, found.theta) == (0.9974499952028023, -0.00021557882988816875)
    assert found.x == 0.0031077973923183677
    assert aligned_ate_rmse(estimate, truth) == 0.1400159634725542
    relative = relative_error(estimate, truth, 2.0)
    assert (relative.translation, relative.rotation) == (0.2164170341900588, 0.0)
    covariance = [[0.04, 0.01, 0.002], [0.01, 0.09, -0.004], [0.002, -0.004, 0.01]]
    assert nees([0.1, -0.2, 0.05], covariance) == 0.9441489361702129
