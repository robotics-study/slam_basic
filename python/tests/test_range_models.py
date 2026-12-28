"""foundations/range_models tests: a mixture that integrates to one, EM that never lowers the
likelihood and recovers known parameters, an exact distance transform, and the likelihoods of
a scan over poses. The C++ mirror pins the same doubles."""

import math
from dataclasses import replace

import numpy as np
import pytest

from slam.core.rng import Rng
from slam.core.types import Pose
from slam.foundations.range_models import (
    BeamModel,
    FieldModel,
    beam_density,
    beam_log_likelihood,
    distance_at,
    distance_field,
    expected_range,
    field_log_likelihood,
    fit_beam_model,
    sample_range,
    scan_correlation,
)
from slam.maps.occupancy_grid import OccupancyGrid2D

MODEL = BeamModel(
    hit=0.8, short=0.1, maximum=0.05, random=0.05, sigma=0.3, rate=0.5, r_max=6.5
)  # fmt: skip
FIELD = FieldModel(hit=0.9, random=0.1, sigma=0.2, r_max=6.5)
POSE = Pose(1.6, 1.3, 0.2)
BEARINGS = [-math.pi + k * math.pi / 12.0 for k in range(24)]


def room() -> OccupancyGrid2D:
    """5 x 4 m with walls all around and one block."""
    pixels = np.full((16, 20), 255, dtype=np.uint8)
    pixels[[0, -1], :] = 0
    pixels[:, [0, -1]] = 0
    pixels[5:8, 11:14] = 0
    return OccupancyGrid2D(pixels, 0.25, (0.0, 0.0))


def clean_scan(grid: OccupancyGrid2D, pose: Pose) -> list[tuple[float, float]]:
    return [(b, expected_range(grid, pose, b, MODEL.r_max)) for b in BEARINGS]


@pytest.mark.parametrize("expected", [4.0, 6.4, 6.5, 0.2])
def test_the_mixture_integrates_to_one(expected: float) -> None:
    n = 40_000
    step = MODEL.r_max / n
    density = sum(beam_density((i + 0.5) * step, expected, MODEL) for i in range(n)) * step
    # The density jumps at the expected range, which costs the midpoint rule half a step there.
    assert density == pytest.approx(1.0 - MODEL.maximum, abs=5e-5)
    assert beam_density(MODEL.r_max, expected, MODEL) == MODEL.maximum


def test_a_blocked_beam_costs_far_less_than_under_a_gaussian() -> None:
    gaussian = replace(MODEL, hit=1.0, short=0.0, maximum=0.0, random=0.0)
    mixture_loss = math.log(beam_density(4.1, 4.0, MODEL) / beam_density(2.0, 4.0, MODEL))
    gaussian_loss = math.log(beam_density(4.1, 4.0, gaussian) / beam_density(2.0, 4.0, gaussian))
    assert mixture_loss == pytest.approx(3.55, abs=0.01)
    assert gaussian_loss == pytest.approx(22.17, abs=0.01)


def test_samples_follow_the_density() -> None:
    rng = Rng(11)
    draws = [sample_range(4.0, MODEL, rng) for _ in range(20_000)]
    assert all(0.0 <= r <= MODEL.r_max for r in draws)
    assert sum(r == MODEL.r_max for r in draws) / len(draws) == pytest.approx(0.05, abs=0.005)
    for lo, hi in [(0.0, 1.0), (1.0, 3.0), (3.5, 4.5), (5.5, 6.5)]:
        n = 2000
        step = (hi - lo) / n
        share = sum(beam_density(lo + (i + 0.5) * step, 4.0, MODEL) for i in range(n)) * step
        assert sum(lo <= r < hi for r in draws) / len(draws) == pytest.approx(share, abs=0.01)


def test_a_sample_near_the_maximum_range_is_redrawn_until_it_fits() -> None:
    rng = Rng(5)
    only_hit = replace(MODEL, hit=1.0, short=0.0, maximum=0.0, random=0.0)
    assert all(sample_range(6.4, only_hit, rng) < MODEL.r_max for _ in range(200))


def test_em_raises_the_likelihood_and_recovers_the_parameters() -> None:
    rng = Rng(3)
    expected = [1.5 + 3.5 * rng.uniform01() for _ in range(2000)]
    readings = [(sample_range(e, MODEL, rng), e) for e in expected]
    start = BeamModel(0.25, 0.25, 0.25, 0.25, sigma=1.0, rate=1.0, r_max=6.5)
    history = fit_beam_model(readings, start, 30)
    values = [fit.log_likelihood for fit in history]
    assert len(history) == 31 and history[0].model == start
    assert all(b >= a - 1e-9 * abs(a) for a, b in zip(values, values[1:], strict=False))
    found = history[-1].model
    assert found.hit + found.short + found.maximum + found.random == pytest.approx(1.0)
    assert found.hit == pytest.approx(0.8, abs=0.03)
    assert found.short == pytest.approx(0.1, abs=0.03)
    assert found.maximum == pytest.approx(0.05, abs=0.015)
    assert found.sigma == pytest.approx(0.3, abs=0.02)
    assert found.rate == pytest.approx(0.5, abs=0.35)
    # The fitted model explains the sample at least as well as the one that generated it.
    truth = sum(math.log(beam_density(r, e, MODEL)) for r, e in readings)
    assert values[-1] > truth


def test_em_leaves_the_parameters_of_unused_components_alone() -> None:
    only_max = replace(MODEL, hit=0.0, short=0.0, maximum=0.5, random=0.5)
    found = fit_beam_model([(6.5, 4.0), (6.5, 3.0)], only_max, 1)[-1].model
    assert (found.maximum, found.random) == (1.0, 0.0)
    assert (found.sigma, found.rate) == (MODEL.sigma, MODEL.rate)
    # Identical residuals would give sigma = 0.
    exact = fit_beam_model([(4.0, 4.0), (3.0, 3.0)], replace(MODEL, short=0.0, hit=0.9), 20)
    assert exact[-1].model.sigma == 1e-3


def test_em_rejects_a_reading_that_the_model_excludes() -> None:
    with pytest.raises(ValueError, match="zero density"):
        fit_beam_model([(6.5, 4.0)], replace(MODEL, maximum=0.0, hit=0.85), 1)


def test_the_distance_field_matches_a_brute_force_search() -> None:
    grid = room()
    field = distance_field(grid)
    cells = [(r, c) for r in range(grid.height) for c in range(grid.width)]
    blocked = [cell for cell in cells if grid.occupied(*cell)]
    for r, c in cells:
        nearest = min((r - a) ** 2 + (c - b) ** 2 for a, b in blocked)
        assert field[r][c] == 0.25 * math.sqrt(nearest)
    empty = OccupancyGrid2D(np.full((3, 4), 255, dtype=np.uint8), 0.25, (0.0, 0.0))
    assert all(math.isinf(d) for row in distance_field(empty) for d in row)


def test_the_interpolated_distance_is_zero_on_a_wall_and_continuous() -> None:
    grid = room()
    field = distance_field(grid)
    assert distance_at(grid, field, 0.25, 1.4) == pytest.approx(0.0, abs=1e-12)
    assert distance_at(grid, field, 0.65, 1.4) == pytest.approx(0.4, abs=1e-12)
    values = [distance_at(grid, field, 0.3 + 0.001 * k, 1.13) for k in range(4400)]
    assert max(abs(b - a) for a, b in zip(values, values[1:], strict=False)) < 0.0015
    assert distance_at(grid, field, -3.0, 50.0) == distance_at(grid, field, 0.1, 3.9)


def test_every_model_prefers_the_true_pose_on_a_clean_scan() -> None:
    grid = room()
    field = distance_field(grid)
    scan = clean_scan(grid, POSE)
    offsets = [(0.4 * i, 0.4 * j) for i in (-1, 0, 1) for j in (-1, 0, 1)]
    poses = [Pose(POSE.x + dx, POSE.y + dy, POSE.theta) for dx, dy in offsets]
    truth = offsets.index((0.0, 0.0))
    for score in (
        [beam_log_likelihood(grid, p, scan, MODEL) for p in poses],
        [field_log_likelihood(grid, field, p, scan, FIELD) for p in poses],
        [scan_correlation(grid, p, scan, MODEL.r_max) for p in poses],
    ):
        assert max(range(len(score)), key=score.__getitem__) == truth
    assert scan_correlation(grid, POSE, scan, MODEL.r_max) > 0.8


def test_the_field_ignores_what_lies_before_the_end_point() -> None:
    """A reading that ends on a wall behind the block passes through an obstacle: the field
    accepts it, the beam model does not."""
    grid = room()
    pose = Pose(1.5, 2.4, 0.0)
    through = [(0.0, 3.25)]
    before = expected_range(grid, pose, 0.0, MODEL.r_max)
    assert before == pytest.approx(1.25)
    field = distance_field(grid)
    assert field_log_likelihood(grid, field, pose, through, FIELD) == pytest.approx(
        field_log_likelihood(grid, field, pose, [(0.0, before)], FIELD)
    )
    assert beam_log_likelihood(grid, pose, through, MODEL) < (
        beam_log_likelihood(grid, pose, [(0.0, before)], MODEL) - 4.0
    )


def test_beams_without_an_echo() -> None:
    grid = room()
    pose = Pose(1.5, 2.4, 0.0)
    silent = [(0.0, MODEL.r_max)]
    assert field_log_likelihood(grid, distance_field(grid), pose, silent, FIELD) == 0.0
    assert beam_log_likelihood(grid, pose, silent, MODEL) == math.log(MODEL.maximum)
    # The scan contains free cells only, so its variance is zero.
    assert scan_correlation(grid, pose, silent, MODEL.r_max) == 0.0


PINS = [0.028965261135914737, 0.42764898813512653, 13.10559194959874, 0.8759760567578591]


def test_pinned_values() -> None:
    grid = room()
    scan = clean_scan(grid, POSE)
    near = Pose(1.7, 1.2, 0.25)
    assert beam_density(2.0, 4.0, MODEL) == PINS[0]
    assert beam_log_likelihood(grid, near, scan, MODEL) == PINS[1]
    assert field_log_likelihood(grid, distance_field(grid), near, scan, FIELD) == PINS[2]
    assert scan_correlation(grid, near, scan, MODEL.r_max) == PINS[3]


def test_pinned_em() -> None:
    rng = Rng(3)
    expected = [1.5 + 3.5 * rng.uniform01() for _ in range(50)]
    readings = [(sample_range(e, MODEL, rng), e) for e in expected]
    fit = fit_beam_model(readings, BeamModel(0.25, 0.25, 0.25, 0.25, 1.0, 1.0, 6.5), 5)[-1]
    assert fit.log_likelihood == -45.94556751258542
    assert (fit.model.sigma, fit.model.rate) == (0.33340152902089903, 0.34780857794621467)
    assert fit.model.hit == 0.7956749621017181
