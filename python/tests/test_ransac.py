"""core.ransac and visual_geometry.line_fitting."""

import math

import numpy as np
import pytest

from slam.core.ransac import ransac, required_samples
from slam.core.rng import Rng
from slam.visual_geometry.line_fitting import (
    distance,
    fit_line,
    line_through,
    ransac_line,
    wall_scan,
)

BOX = ((0.0, 0.0), (8.0, 6.0))
WALL = ((0.5, 1.0), (7.5, 3.0))


def test_required_samples_matches_the_table() -> None:
    """Hartley & Zisserman, Table 4.3 (confidence 0.99)."""
    for size, outliers, expected in (
        (2, 0.05, 2), (2, 0.5, 17), (4, 0.2, 9), (4, 0.5, 72), (7, 0.3, 54), (8, 0.5, 1177),
    ):  # fmt: skip
        assert required_samples(1.0 - outliers, size, 0.99, 10**6) == expected
    assert required_samples(1.0, 2, 0.99, 100) == 1
    assert required_samples(0.0, 2, 0.99, 100) == 100
    assert required_samples(0.01, 8, 0.99, 100) == 100
    assert required_samples(1e-3, 8, 0.99, 100) == 100  # 1 - w^s rounds to 1


def test_required_samples_reaches_the_confidence() -> None:
    """Share of runs with at least one clean sample after N draws."""
    rng, w, s = Rng(1), 0.6, 3
    n = required_samples(w, s, 0.9, 1000)
    runs = 4000
    hit = sum(
        any(all(rng.uniform01() < w for _ in range(s)) for _ in range(n)) for _ in range(runs)
    )
    assert hit / runs == pytest.approx(1 - (1 - w**s) ** n, abs=0.02)
    assert hit / runs > 0.88


def test_fit_line_minimizes_perpendicular_distance() -> None:
    rng = Rng(3)
    points = wall_scan(*WALL, 40, 0, 0.05, BOX, rng)
    line = fit_line(points)
    assert math.hypot(line[0], line[1]) == pytest.approx(1.0, abs=1e-15)
    centered = np.array(points) - np.mean(np.array(points), axis=0)
    smallest = np.linalg.svd(centered, compute_uv=False)[-1]
    assert sum(distance(line, p) ** 2 for p in points) == pytest.approx(smallest**2, abs=1e-12)


def test_line_through() -> None:
    line = line_through((1.0, 1.0), (4.0, 5.0))
    assert line is not None
    assert distance(line, (7.0, 9.0)) == pytest.approx(0.0, abs=1e-15)
    assert distance(line, (5.0, -2.0)) == pytest.approx(5.0)
    assert line_through((1.0, 1.0), (1.0, 1.0)) is None


def _angle(line: tuple[float, float, float]) -> float:
    """Degrees between the line and the wall."""
    dx, dy = WALL[1][0] - WALL[0][0], WALL[1][1] - WALL[0][1]
    return math.degrees(math.asin(abs(line[0] * dx + line[1] * dy) / math.hypot(dx, dy)))


def test_ransac_finds_the_wall_where_least_squares_fails() -> None:
    robust, plain = [], []
    for seed in range(20):
        rng = Rng(seed)
        points = wall_scan(*WALL, 60, 30, 0.03, BOX, rng)
        found = ransac_line(points, 0.09, rng)
        assert found is not None
        line, search = found
        robust.append(_angle(line))
        plain.append(_angle(fit_line(points)))
        assert sum(i >= 30 for i in search.inliers) >= 27
        assert len(search.trials) == search.trials[-1].needed or (
            len(search.trials) > search.trials[-1].needed
        )
    assert max(robust) < 1.0
    assert np.median(plain) > 3.0


def test_trials_record_the_search() -> None:
    rng = Rng(5)
    points = wall_scan(*WALL, 30, 12, 0.03, BOX, rng)
    found = ransac_line(points, 0.09, rng, 0.99, 200)
    assert found is not None
    trials = found[1].trials
    assert [t.best for t in trials] == list(np.maximum.accumulate([t.best for t in trials]))
    assert all(len(set(t.sample)) == 2 for t in trials)
    assert trials[-1].best == len(found[1].inliers) == max(t.support for t in trials)
    assert trials[-1].needed == required_samples(trials[-1].best / 30, 2, 0.99, 200)


def test_degenerate_input() -> None:
    rng = Rng(1)
    assert ransac_line([(1.0, 1.0)], 0.1, rng) is None
    assert ransac_line([(1.0, 1.0)] * 5, 0.1, rng, 0.99, 10) is None
    with pytest.raises(ValueError):
        ransac(3, 2, lambda s: [], lambda m, i: 0.0, 0.1, rng, confidence=1.0)


def test_several_models_per_sample() -> None:
    """Of the candidates of one sample the one with the larger support is kept."""
    data = [0.0, 0.0, 0.0, 5.0]
    found = ransac(4, 1, lambda s: [5.0, 0.0], lambda m, i: abs(data[i] - m), 0.1, Rng(2))
    assert found is not None
    assert found.model == 0.0 and found.inliers == (0, 1, 2)
    assert found.trials[0].support == 3
