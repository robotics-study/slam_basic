"""Simulated loop closure front end: correct, aliased and random constraints."""

import math
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, grid_from

from slam.core.geometry import pose_compose, pose_minus
from slam.core.loops import LoopClosureSimulator
from slam.core.sim import build_episode, resample
from slam.core.types import (
    LoopClosure,
    LoopClosureConfig,
    PlaceAlias,
    Pose,
    SensorConfig,
    Step,
    Twist,
)
from slam.demos.demo_common import episode_of
from slam.maps.loader import load_scenario

# Two laps of a 4 m square, 1 m per step: step k and step k + 16 share a pose.
SQUARE = [(1.0, 1.0), (5.0, 1.0), (5.0, 5.0), (1.0, 5.0)]
POSES = resample([*SQUARE, *SQUARE, SQUARE[0]], 1.0)
EXACT = LoopClosureConfig(radius=0.5, min_gap=5, sigma_xy=0.0, sigma_theta=0.0)

Found = dict[int, list[tuple[LoopClosure, bool]]]


def _found(config: LoopClosureConfig, poses: list[Pose] = POSES, seed: int = 42) -> Found:
    simulator = LoopClosureSimulator(config, poses, seed)
    out: Found = {}
    for j in range(len(poses)):
        loops, inliers = simulator.at(j)
        out[j] = list(zip(loops, inliers, strict=True))
    return out


def test_noise_free_closures_are_exact_and_appear_only_on_the_second_lap() -> None:
    assert len(POSES) == 33
    for j, labeled in _found(EXACT).items():
        if j < 16:
            assert labeled == []
            continue
        ((loop, correct),) = labeled
        assert correct
        assert loop.i == j - 16 if j < 32 else loop.i in (0, 16)
        assert loop.d == pose_minus(POSES[loop.i], POSES[j])


def test_min_gap_excludes_the_recent_past() -> None:
    poses = [Pose(0.0, 0.0, 0.0)] * 8
    found = _found(replace(EXACT, min_gap=5), poses)
    assert [len(found[j]) for j in range(8)] == [0, 0, 0, 0, 0, 1, 1, 1]
    # Equal distances resolve to the smallest index.
    assert all(found[j][0][0].i == 0 for j in (5, 6, 7))


def test_aliased_closures_agree_on_one_wrong_transform() -> None:
    # The place (5, 3) heading north looks like the place (1, 3) heading south.
    north, south = Pose(5.0, 3.0, math.pi / 2), Pose(1.0, 3.0, -math.pi / 2)
    config = replace(EXACT, aliases=(PlaceAlias(a=north, b=south, radius=0.1),))
    found = _found(config)
    wrong = [(j, loop) for j, labeled in found.items() for loop, ok in labeled if not ok]
    # Step 6 is at north, step 14 at south; both return one lap later.
    assert [(j, loop.i) for j, loop in wrong] == [(14, 6), (22, 14), (30, 6)]
    for j, loop in wrong:
        claimed = pose_compose(POSES[loop.i], loop.d)
        twin, origin = (south, north) if j in (14, 30) else (north, south)
        expected = pose_compose(origin, pose_minus(twin, POSES[j]))
        assert (claimed.x, claimed.y) == pytest.approx((expected.x, expected.y), abs=1e-12)
        assert math.hypot(claimed.x - POSES[j].x, claimed.y - POSES[j].y) > 3.9


def test_random_closures_link_places_that_are_apart() -> None:
    poses = POSES * 40
    found = _found(replace(EXACT, p_detect=0.0, p_false=0.25, sigma_theta=0.1), poses)
    wrong = [(j, loop) for j, labeled in found.items() for loop, ok in labeled if not ok]
    assert all(ok is False for labeled in found.values() for _, ok in labeled)
    assert len(wrong) / len(poses) == pytest.approx(0.25, abs=0.04)
    for j, loop in wrong:
        a, b = poses[loop.i], poses[j]
        assert j - loop.i >= 5 and math.hypot(a.x - b.x, a.y - b.y) > 0.5
        assert abs(loop.d.dx) <= 0.5 and abs(loop.d.dy) <= 0.5
    spread = math.sqrt(sum(loop.d.dtheta**2 for _, loop in wrong) / len(wrong))
    assert spread == pytest.approx(0.1, rel=0.12)


def test_measurement_noise_and_detection_rate() -> None:
    poses = POSES * 60
    config = replace(EXACT, sigma_xy=0.05, sigma_theta=0.02, p_detect=0.4)
    found = _found(config, poses)
    errors: list[Twist] = []
    for j, labeled in found.items():
        for loop, _ in labeled:
            exact = pose_minus(poses[loop.i], poses[j])
            errors.append(Twist(loop.d.dx - exact.dx, loop.d.dy - exact.dy,
                                math.remainder(loop.d.dtheta - exact.dtheta, 2 * math.pi)))
    assert len(errors) / (len(poses) - 16) == pytest.approx(0.4, abs=0.04)
    for values, sigma in (
        ([e.dx for e in errors], 0.05),
        ([e.dy for e in errors], 0.05),
        ([e.dtheta for e in errors], 0.02),
    ):
        assert math.sqrt(sum(v * v for v in values) / len(values)) == pytest.approx(sigma, rel=0.1)


def _without_loops(step: Step) -> Step:
    return replace(step, loops=None, loop_inliers=None)


def test_wrong_closures_do_not_disturb_anything_else() -> None:
    scenario = load_scenario(SCENARIO_DIR / "loop01_wrong_loops.yaml")
    assert scenario.loops is not None
    plain = episode_of(replace(scenario, loops=None))
    clean = episode_of(replace(scenario, loops=replace(scenario.loops, p_false=0.0)))
    noisy = episode_of(replace(scenario, loops=replace(scenario.loops, p_false=0.8)))
    assert all(s.loops is None for s in plain.steps)
    for a, b, c in zip(plain.steps, clean.steps, noisy.steps, strict=True):
        assert a == _without_loops(b) == _without_loops(c)
        correct = [x for x, ok in zip(c.loops or (), c.loop_inliers or (), strict=True) if ok]
        assert list(b.loops or ()) == correct
    assert sum(ok is False for s in noisy.steps for ok in s.loop_inliers or ()) > 50


def test_steps_list_closures_by_past_index() -> None:
    episode = episode_of(load_scenario(SCENARIO_DIR / "loop01_wrong_loops.yaml"))
    indices = [[loop.i for loop in s.loops or ()] for s in episode.steps]
    assert any(len(i) > 1 for i in indices)
    assert all(i == sorted(i) for i in indices)


def test_ambiguous_places_mislead_before_the_robot_returns() -> None:
    episode = episode_of(load_scenario(SCENARIO_DIR / "loop01_ambiguous_places.yaml"))
    labels = [(s.t, ok) for s in episode.steps for ok in s.loop_inliers or ()]
    assert min(t for t, ok in labels if not ok) < min(t for t, ok in labels if ok)


def test_closures_combine_with_any_sensor() -> None:
    sensor = SensorConfig(type="beam", range_max=5.0, sigma_range=0.01, beams=3, fov_deg=90.0)
    config = replace(EXACT, min_gap=1, radius=3.0)
    episode = build_episode(grid_from(["......"] * 3), [(0.5, 1.5), (2.5, 1.5)], 1.0, sensor,
                            None, 0.0, 0.0, 1, loops=config)
    assert [len(s.loops or ()) for s in episode.steps] == [0, 1, 1]
    assert all(s.scan is not None for s in episode.steps)
