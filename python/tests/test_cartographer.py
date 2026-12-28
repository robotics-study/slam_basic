"""Cartographer: the submap, the exactness of branch and bound, and the complete system."""

from __future__ import annotations

import dataclasses
import functools
import io
import math
from pathlib import Path

import pytest

from slam.core.estimator import Capability
from slam.core.factors import pose_information
from slam.core.geometry import pose_minus, robot_to_world, world_to_robot, wrap
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.rng import Rng
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, EstimateResult, Point, Pose
from slam.demos.demo_common import episode_of
from slam.graph_based.branch_and_bound import ScorePyramid, Window, search
from slam.graph_based.cartographer import Cartographer
from slam.graph_based.submap import (
    P_MAX,
    P_MIN,
    Submap,
    log_odds,
    match,
    occupied_space_residual,
)
from slam.maps.loader import load_scenario

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs/graph_based/cartographer.yaml"
SCENARIO = ROOT / "maps/scenarios/loop01_scan_ring.yaml"
HIT = log_odds(0.7)
MISS = log_odds(0.4)
ORIGIN = Pose(0.0, 0.0, 0.0)


def room(pose: Pose, beams: int = 72) -> tuple[Point, ...]:
    """End points on the walls x = 3, x = -2, y = 2 and y = -1.5, seen from `pose`."""
    out: list[Point] = []
    for k in range(beams):
        angle = pose.theta + 2.0 * math.pi * k / beams
        dx, dy = math.cos(angle), math.sin(angle)
        reach = min(
            (limit - start) / d
            for limit, start, d in (
                (3.0, pose.x, dx), (-2.0, pose.x, dx), (2.0, pose.y, dy), (-1.5, pose.y, dy)
            )
            if (limit - start) * d > 0.0
        )
        out.append(world_to_robot((pose.x + reach * dx, pose.y + reach * dy), pose))
    return tuple(out)


def room_submap(resolution: float = 0.1) -> Submap:
    submap = Submap(0, resolution, 5.0)
    for x in (0.0, 0.3, 0.6):
        pose = Pose(x, 0.1, 0.05 * x)
        submap.insert(pose, room(pose), HIT, MISS)
    return submap


def test_a_scan_updates_every_cell_once() -> None:
    submap = Submap(0, 0.1, 2.0)
    # Two beams in the same direction: the cells of the shorter one are passed twice, and
    # its end point lies on the longer one.
    submap.insert(ORIGIN, ((1.05, 0.05), (0.55, 0.05)), HIT, MISS)
    row, start = submap.world_to_cell(0.0, 0.05)
    assert submap.at(row, start) == pytest.approx(0.4)
    assert submap.at(row, start + 5) == pytest.approx(0.7)  # a hit is not lowered by a miss
    assert submap.at(row, start + 10) == pytest.approx(0.7)
    assert submap.at(row + 1, start) == P_MIN and submap.at(-1, 0) == P_MIN
    submap.insert(ORIGIN, ((1.05, 0.05),), HIT, MISS)
    # odds 7/3 squared = 49/9
    assert submap.at(row, start + 10) == pytest.approx(49.0 / 58.0)
    for _ in range(50):
        submap.insert(ORIGIN, ((1.05, 0.05),), HIT, MISS)
    assert submap.at(row, start + 10) == pytest.approx(P_MAX)
    assert submap.at(row, start) == pytest.approx(P_MIN)
    assert submap.scans == 52 and submap.height == submap.size == 40


def test_interpolation_passes_through_the_cells_and_has_the_right_slope() -> None:
    submap = room_submap()
    row, col = submap.world_to_cell(2.95, 0.55)
    x = -submap.half + (col + 0.5) * submap.resolution
    y = -submap.half + (submap.size - 1 - row + 0.5) * submap.resolution
    assert submap.smooth(x, y)[0] == pytest.approx(submap.at(row, col), abs=1e-9)
    h = 1e-6
    for px, py in ((2.93, 0.42), (-1.97, -0.71), (1.234, 1.961)):
        _, mx, my = submap.smooth(px, py)
        dx = (submap.smooth(px + h, py)[0] - submap.smooth(px - h, py)[0]) / (2.0 * h)
        dy = (submap.smooth(px, py + h)[0] - submap.smooth(px, py - h)[0]) / (2.0 * h)
        assert mx == pytest.approx(dx, abs=1e-5) and my == pytest.approx(dy, abs=1e-5)


def test_residual_jacobian_matches_finite_differences() -> None:
    residual = occupied_space_residual(room_submap(), (2.4, 0.7), [[1.0]])
    state = [0.52, -0.03, 0.04]
    _, blocks = residual.evaluate([state])
    h = 1e-6
    for k in range(3):
        up = [v + (h if i == k else 0.0) for i, v in enumerate(state)]
        down = [v - (h if i == k else 0.0) for i, v in enumerate(state)]
        slope = (residual.evaluate([up])[0][0] - residual.evaluate([down])[0][0]) / (2.0 * h)
        assert blocks[0][0][k] == pytest.approx(slope, abs=1e-5)


def test_matching_recovers_a_displaced_scan() -> None:
    truth = Pose(0.4, -0.1, 0.1)
    guess = Pose(0.47, -0.04, 0.06)
    weak = pose_information(1.0, 1.0)
    found = match(room_submap(0.05), room(truth), guess, weak, 0.1)
    assert math.hypot(found.x - truth.x, found.y - truth.y) < 0.03  # guess: 0.09
    assert abs(found.theta - truth.theta) < 0.005  # guess: 0.04
    # Without a scan the prior is all there is.
    assert match(room_submap(), (), guess, weak, 0.1) == guess


def test_pyramid_level_is_the_maximum_over_its_block() -> None:
    submap = room_submap()
    pyramid = ScorePyramid(submap, 3)
    assert pyramid.depth == 3
    rng = Rng(7)
    for _ in range(300):
        r = int(rng.uniform01() * 130.0) - 15
        c = int(rng.uniform01() * 130.0) - 15
        for h in range(4):
            block = [submap.at(r + i, c + j) for i in range(1 << h) for j in range(1 << h)]
            assert pyramid.score(h, [(r, c)], 0, 0) == max(block)


def test_branch_and_bound_equals_the_exhaustive_search() -> None:
    submap = room_submap()
    window = Window(0.6, 0.2, submap.resolution)
    rng = Rng(3)
    for _ in range(6):
        truth = Pose(0.8 * rng.uniform01() - 0.2, 0.6 * rng.uniform01() - 0.3, 0.0)
        scan = room(truth, 40)
        guess = Pose(truth.x + 0.3, truth.y - 0.25, 0.08)
        full = search(submap, ScorePyramid(submap, 0), scan, guess, window, 0.2)
        assert full is not None and full.evaluations == full.candidates
        for depth in (1, 2, 4):
            fast = search(submap, ScorePyramid(submap, depth), scan, guess, window, 0.2)
            assert fast is not None
            assert fast.score == full.score and fast.evaluations < full.evaluations
        assert math.hypot(full.pose.x - truth.x, full.pose.y - truth.y) < 0.15


def test_the_score_belongs_to_the_returned_pose() -> None:
    submap = room_submap()
    scan = room(Pose(0.2, 0.1, 0.0), 40)
    found = search(
        submap, ScorePyramid(submap, 3), scan, Pose(0.5, -0.2, 0.05), Window(0.6, 0.2, 0.1), 0.2
    )
    assert found is not None
    total = 0.0
    for z in scan:
        total += submap.at(*submap.world_to_cell(*robot_to_world(z, found.pose)))
    assert found.score == pytest.approx(total / len(scan), abs=0.05)


def test_no_match_below_the_minimum_score() -> None:
    submap = room_submap()
    scan = tuple((0.3 * x, 0.3 * y) for x, y in room(ORIGIN))  # a room of another size
    pyramid = ScorePyramid(submap, 3)
    assert search(submap, pyramid, scan, ORIGIN, Window(0.3, 0.1, 0.1), 0.6) is None


def test_angle_step_moves_the_farthest_point_by_one_cell() -> None:
    window = Window(1.0, 0.3, 0.05)
    step = window.angle_step(((1.0, 0.0), (3.0, 4.0)))
    assert 2.0 * 5.0 * math.sin(0.5 * step) == pytest.approx(0.05)
    assert window.cells() == 20


# --- the complete system --------------------------------------------------------


def ring(noise: float = 1.0) -> Episode:
    sc = load_scenario(SCENARIO)
    return episode_of(
        dataclasses.replace(
            sc,
            sigma_xy=sc.sigma_xy * noise,
            sigma_theta=sc.sigma_theta * noise,
            sensor=dataclasses.replace(sc.sensor, sigma_range=sc.sensor.sigma_range * noise),
        )
    )


def run(
    episode: Episode, recorder: TraceRecorder | None = None, **changes: float | bool
) -> tuple[Cartographer, EstimateResult, dict[str, float]]:
    params = ParamSet.from_yaml(CONFIG)
    for name, value in changes.items():
        params.set(name, value)
    estimator = Cartographer(params)
    result = estimator.run(episode, recorder)
    return estimator, result, evaluate(result, episode)


@functools.cache
def front_end_only() -> tuple[EstimateResult, dict[str, float]]:
    _, result, metrics = run(ring(), close_loops=False)
    return result, metrics


def test_loop_closure_lowers_the_error() -> None:
    trace = io.StringIO()
    estimator, after, closed = run(ring(), TraceRecorder(trace))
    before, front_end = front_end_only()
    assert estimator.name == "cartographer"
    assert estimator.required_capabilities() == {Capability.BEAM}
    assert closed["ate_rmse"] < 0.1 < 0.15 < front_end["ate_rmse"]
    assert closed["map_iou"] > 0.28
    text = trace.getvalue().replace(" ", "")
    assert text.count('"loop":true') == len(estimator.matches) > 10
    assert text.count('"trajectory_found"') > 2
    # A submap moves as a rigid body: its first scans keep their relative poses.
    for j in range(1, 10):
        a = pose_minus(before.poses[0], before.poses[j])
        b = pose_minus(after.poses[0], after.poses[j])
        assert math.hypot(a.dx - b.dx, a.dy - b.dy) < 0.05


def test_without_noise_only_the_cell_size_limits_the_accuracy() -> None:
    episode = ring(noise=0.0)
    _, _, coarse = run(episode, close_loops=False)
    _, result, fine = run(episode, close_loops=False, resolution=0.05)
    assert coarse["rpe_rmse"] < 0.2 * 0.15 + 0.005
    assert fine["rpe_rmse"] < 0.5 * coarse["rpe_rmse"]
    for pose, step in zip(result.poses, episode.steps, strict=True):
        assert abs(wrap(pose.theta - step.gt.theta)) < 0.02


def test_the_depth_of_the_tree_does_not_change_the_result() -> None:
    episode = ring()
    deep, deep_result, _ = run(episode, window_xy=0.5)
    flat, flat_result, _ = run(episode, window_xy=0.5, branch_depth=0)
    assert deep_result.poses == flat_result.poses
    assert sum(m.evaluations for m in deep.matches) < 0.4 * sum(
        m.evaluations for m in flat.matches
    )


@pytest.mark.parametrize(
    ("name", "value"),
    [("submap_scans", 0), ("p_hit", 0.4), ("p_miss", 0.6), ("resolution", 0.0), ("min_score", 1.5)],
)
def test_invalid_parameters_are_rejected(name: str, value: float) -> None:
    with pytest.raises(ParamError):
        ParamSet.from_yaml(CONFIG).set(name, value)
