"""gmapping: the tile map against grid_mapping, the likelihood on a wall, the proposal and its
weight against direct sums, and whole runs on a loop. The C++ test pins the same doubles."""

import dataclasses
import io
import json
import math

import pytest
from conftest import SCENARIO_DIR, config, grid_from

from slam.core.geometry import pose_compose
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet, ParamValue
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, EstimateResult, Point, Pose, Twist
from slam.demos.demo_common import episode_of
from slam.filter_based.gmapping import GMapping, ScanLikelihood, TileMap
from slam.filtering.grid_mapping import GridMapping
from slam.maps.loader import load_scenario


def _params(**values: ParamValue) -> ParamSet:
    p = ParamSet.from_yaml(str(config("gmapping")))
    for key, value in values.items():
        p.set(key, value)
    return p


def _episode(steps: int | None = None, seed: int = 42, noise: float = 1.0) -> Episode:
    sc = load_scenario(SCENARIO_DIR / "loop01_scan_ring.yaml")
    sc = dataclasses.replace(
        sc, seed=seed, sigma_xy=noise * sc.sigma_xy, sigma_theta=noise * sc.sigma_theta
    )
    episode = episode_of(sc)
    return dataclasses.replace(episode, steps=episode.steps[:steps])


def _wall() -> tuple[TileMap, list[Point]]:
    """A straight wall at y = 2.02 seen from (4, 1), one end point per half cell."""
    grid = grid_from(["." * 10] * 6)
    ends = [(1.25 + 0.5 * k, 2.02) for k in range(12)]
    scan = tuple((x - 4.0, y - 1.0) for x, y in ends)
    return TileMap.empty(grid).updated(Pose(4.0, 1.0, 0.0), scan, 2.0), list(scan)


def test_params_come_from_the_yaml() -> None:
    params = _params()
    assert params.algorithm == "gmapping" and params.scenarios == ["loop01_scan_ring"]
    assert params.get_int("n_particles") == 10 and params.get_bool("improved_proposal")
    with pytest.raises(ParamError):
        params.set("n_particles", 0)
    with pytest.raises(ParamError):
        params.set("p_hit", 0.4)


def test_tile_map_equals_the_dense_map_of_grid_mapping() -> None:
    episode = _episode(steps=6, noise=0.0)
    dense = GridMapping(ParamSet.from_yaml(str(config("grid_mapping"))))
    start = episode.steps[0].gt
    for key, value in (("x0", start.x), ("y0", start.y), ("theta_deg", 90.0)):
        dense.params.set(key, value)
    dense = GridMapping(dense.params)
    result = dense.run(episode)
    assert result.grid is not None
    empty = tiles = TileMap.empty(episode.grid)
    logit = math.log(0.9 / (1.0 - 0.9))
    for step, pose in zip(episode.steps, result.poses, strict=True):
        assert step.scan is not None
        tiles = tiles.updated(pose, step.scan, logit)
    changed = {(r, c): v for r, c, v in tiles.changes(empty)}
    for r in range(episode.grid.height):
        for c in range(episode.grid.width):
            assert changed.get((r, c), 0.0) == result.grid.log_odds[r][c]


def test_updating_a_map_leaves_the_old_one_and_shares_the_rest() -> None:
    grid = grid_from(["." * 32] * 8)
    before = TileMap.empty(grid).updated(Pose(1.5, 1.5, 0.0), ((25.0, 0.0),), 1.0)
    after = before.updated(Pose(1.5, 1.5, 0.0), ((3.0, 0.0),), 1.0)
    assert before.changes(before) == []
    assert [new is old for new, old in zip(after.tiles, before.tiles, strict=True)] == [
        False, True, True, True,
    ]
    assert len(after.changes(before)) == 4  # three cells passed and the cell of the end point


def test_likelihood_is_flat_along_a_wall_and_quadratic_across_it() -> None:
    tiles, scan = _wall()
    likelihood = ScanLikelihood(tiles, tuple(scan[3:9]), 0.1)
    best, matched = likelihood.at(Pose(4.0, 1.0, 0.0))
    assert best == pytest.approx(0.0, abs=1e-20) and matched == 6
    # Along the wall the end points stay on its segments.
    for slide in (-0.4, 0.2, 0.7):
        assert likelihood.at(Pose(4.0 + slide, 1.0, 0.0))[0] == pytest.approx(0.0, abs=1e-20)
    # Across it every beam is off by the shift: −6·d²/(2σ²).
    assert likelihood.at(Pose(4.0, 1.05, 0.0))[0] == pytest.approx(-6 * 0.05**2 / (2 * 0.1**2))
    # A beam counts at most one cell of distance (the cells are 1 m wide here).
    assert likelihood.at(Pose(4.0, -20.0, 0.0)) == (pytest.approx(-6 / (2 * 0.1**2)), 0)


def test_single_occupied_cell_is_a_point() -> None:
    grid = grid_from(["." * 6] * 5)
    tiles = TileMap.empty(grid).updated(Pose(1.0, 2.5, 0.0), ((2.0, 0.0),), 2.0)
    likelihood = ScanLikelihood(tiles, ((2.0, 0.0),), 0.5)
    assert likelihood.at(Pose(1.3, 2.9, 0.0))[0] == pytest.approx(-0.25 / (2 * 0.25))
    assert tiles.surface(-1, 0) is None and tiles.surface(0, 0) is None


def test_proposal_is_wide_along_the_wall_and_narrow_across() -> None:
    """Only the odometry limits the position along a wall, so the drawn poses spread by its σ
    there and by about σ_hit/√beams across it."""
    tiles, scan = _wall()
    est = GMapping(_params(
        lattice_xy=0.05, lattice_theta=0.005, sigma_xy=0.05, sigma_theta=0.01, sigma_hit=0.05,
    ))
    likelihood = ScanLikelihood(tiles, tuple(scan[3:9]), 0.05)
    before, u = Pose(3.5, 1.0, 0.0), Twist(0.5, 0.0, 0.0)
    drawn = []
    for _ in range(500):
        eps = (est._rng.gaussian(), est._rng.gaussian(), est._rng.gaussian())
        drawn.append(est._draw(before, u, likelihood, eps)[0])
    along = math.sqrt(sum((p.x - 4.0) ** 2 for p in drawn) / len(drawn))
    across = math.sqrt(sum((p.y - 1.0) ** 2 for p in drawn) / len(drawn))
    assert along == pytest.approx(0.05, rel=0.15)  # the lattice ends at ±2σ
    assert across < 0.6 * along


def test_weight_factor_is_the_sum_over_the_lattice() -> None:
    tiles, scan = _wall()
    est = GMapping(_params())
    likelihood = ScanLikelihood(tiles, tuple(scan), 0.1)
    before, u = Pose(3.52, 0.97, 0.01), Twist(0.5, 0.02, 0.0)
    mode, _ = est._climb(before, u, likelihood)
    expected = 0.0
    for i in range(-2, 3):
        for j in range(-2, 3):
            for k in range(-2, 3):
                pose = pose_compose(mode, Twist(0.03 * i, 0.03 * j, 0.005 * k))
                value = likelihood.at(pose)[0] + est._log_motion(before, u, pose)
                expected += math.exp(value)
    factor = est._draw(before, u, likelihood, (0.3, -1.0, 0.5))[1]
    cell = 0.03 * 0.03 * 0.005 / ((2.0 * math.pi) ** 1.5 * 0.05 * 0.05 * 0.035)
    assert factor == pytest.approx(math.log(expected * cell))
    # The weight does not depend on the draw, unlike with the motion model as proposal.
    assert est._draw(before, u, likelihood, (2.0, 1.0, -1.0))[1] == factor


def test_a_scan_that_misses_the_map_falls_back_to_the_motion_model() -> None:
    tiles, _ = _wall()
    est = GMapping(_params())
    away = ScanLikelihood(tiles, ((0.0, -0.5), (0.4, -0.5)), 0.1)
    pose, factor = est._draw(Pose(3.5, 1.0, 0.0), Twist(0.5, 0.0, 0.0), away, (1.0, -2.0, 1.0))
    assert (pose.x, pose.y, pose.theta) == (4.05, 0.9, 0.035)
    assert factor == away.at(pose)[0]


def test_both_proposals_weight_on_the_same_scale() -> None:
    """A likelihood that is almost constant over the lattice: its integral with the motion
    model is the likelihood itself, whichever proposal is used. The noise is as narrow as the
    lattice allows, so that the sum over it covers the whole motion model."""
    tiles, scan = _wall()
    noise = {"sigma_xy": 0.02, "sigma_theta": 0.02, "lattice_xy": 0.02, "lattice_theta": 0.02,
             "sigma_hit": 1.0}
    likelihood = ScanLikelihood(tiles, tuple(scan), 1.0)
    before, u = Pose(3.5, 1.0, 0.0), Twist(0.5, 0.0, 0.0)
    factors = [
        GMapping(_params(improved_proposal=improved, **noise))._draw(
            before, u, likelihood, (0.0, 0.0, 0.0))[1]
        for improved in (True, False)
    ]
    # Two standard deviations on each side leave out a few percent per axis.
    assert factors[0] == pytest.approx(factors[1], abs=0.05)


def test_without_odometry_noise_the_error_is_below_half_a_cell() -> None:
    episode = _episode(noise=0.0)
    result = GMapping(_params(n_particles=2, sigma_xy=0.001, sigma_theta=0.001)).run(episode)
    assert evaluate(result, episode)["ate_rmse"] < 0.125


def test_loop_is_pinned_and_beats_dead_reckoning() -> None:
    episode = _episode()
    est = GMapping(_params(n_particles=5))
    out = io.StringIO()
    result = est.run(episode, TraceRecorder(out))
    metrics = evaluate(result, episode)
    assert metrics["ate_rmse"] == 0.13412528179990035
    assert metrics["map_iou"] == 0.3277777777777778
    assert metrics["rpe_rmse"] == 0.061358091303007976
    path = [episode.steps[0].gt]
    for step in episode.steps[1:]:
        assert step.odom is not None
        path.append(pose_compose(path[-1], step.odom))
    drift = evaluate(EstimateResult(poses=tuple(path)), episode)
    assert metrics["ate_rmse"] < 0.3 * drift["ate_rmse"]
    referenced, stored = est.tile_counts()
    assert stored < 0.6 * referenced

    events = [json.loads(line) for line in out.getvalue().splitlines()]
    kinds = [e["event"] for e in events if e.get("t") == 5]
    assert kinds == ["step_observed", "pose_estimated", "particles_updated", "map_updated"]
    # The accumulated differences are the final map.
    total: dict[tuple[int, int], float] = {}
    for e in events:
        for r, c, v in e.get("cells", []):
            total[(r, c)] = v
    assert result.grid is not None
    assert all(result.grid.log_odds[r][c] == v for (r, c), v in total.items())


def test_motion_proposal_needs_no_matching() -> None:
    episode = _episode(steps=20)
    est = GMapping(_params(improved_proposal=False, resample_threshold=1.0))
    metrics = evaluate(est.run(episode), episode)
    assert metrics["ate_rmse"] < 0.3
    assert est.required_capabilities() and est.name == "gmapping"
