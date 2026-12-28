"""Landmark detections of unknown correspondence: missed, false, shuffled."""

import math
from dataclasses import replace

import pytest
from conftest import grid_from

from slam.core.sim import build_episode
from slam.core.types import Episode, SensorConfig

LANDMARKS = ((2.5, 5.5), (5.5, 2.5), (8.5, 7.5))
SENSOR = SensorConfig(type="detections", range_max=20.0, sigma_range=0.05, sigma_bearing=0.03)


def _episode(sensor: SensorConfig, steps: int = 1, seed: int = 42) -> Episode:
    grid = grid_from(["." * 12] * 12)
    path = [(1.5, 1.5), (1.5 + 0.001 * steps, 1.5)]
    return build_episode(grid, path, 0.001, sensor, LANDMARKS, 0.0, 0.0, seed)


def test_defaults_report_every_visible_landmark_with_the_noise_of_known_ids() -> None:
    # With p_detect = 1 and no false detections the first step consumes the same draws as
    # the "landmarks" sensor, then the shuffle permutes the list.
    step = _episode(SENSOR).steps[0]
    known = _episode(replace(SENSOR, type="landmarks")).steps[0]
    assert step.obs is None and step.detections is not None and step.detection_ids is not None
    assert sorted(step.detection_ids) == [0, 1, 2]
    by_id = dict(zip(step.detection_ids, step.detections, strict=True))
    assert known.obs is not None and known.detections is None
    for o in known.obs:
        assert (by_id[o.id].bearing, by_id[o.id].range) == (o.bearing, o.range)


def test_zero_noise_gives_the_exact_geometry() -> None:
    step = _episode(replace(SENSOR, sigma_range=0.0, sigma_bearing=0.0)).steps[0]
    assert step.detections is not None and step.detection_ids is not None
    for detection, lm_id in zip(step.detections, step.detection_ids, strict=True):
        x, y = LANDMARKS[lm_id]
        assert detection.range == math.hypot(x - 1.5, y - 1.5)
        assert detection.bearing == pytest.approx(math.atan2(y - 1.5, x - 1.5), abs=1e-15)


def test_empirical_miss_and_false_rates() -> None:
    n = 4000
    sensor = replace(SENSOR, p_detect=0.8, false_rate=1.5)
    steps = _episode(sensor, steps=n).steps
    ids = [i for s in steps for i in s.detection_ids or ()]
    false = [d for s in steps for d, i in zip(s.detections or (), s.detection_ids or (),
                                              strict=True) if i < 0]
    # Standard errors: 0.0037 for the detection rate, 0.019 for the false rate.
    assert (len(ids) - len(false)) / (3 * len(steps)) == pytest.approx(0.8, abs=0.015)
    assert len(false) / len(steps) == pytest.approx(1.5, abs=0.08)
    # False detections are uniform over [-pi, pi) x [0, range_max).
    assert all(-math.pi <= d.bearing < math.pi and 0.0 <= d.range < 20.0 for d in false)
    mean_range = sum(d.range for d in false) / len(false)
    mean_bearing = sum(d.bearing for d in false) / len(false)
    var_bearing = sum(d.bearing**2 for d in false) / len(false)
    assert mean_range == pytest.approx(10.0, abs=0.35)
    assert mean_bearing == pytest.approx(0.0, abs=0.12)
    assert var_bearing == pytest.approx(math.pi**2 / 3, rel=0.05)


def test_list_position_does_not_reveal_the_landmark() -> None:
    n = 3000
    steps = _episode(SENSOR, steps=n).steps
    first = [s.detection_ids[0] for s in steps if s.detection_ids]
    for lm_id in range(3):
        assert first.count(lm_id) / len(first) == pytest.approx(1 / 3, abs=0.04)


def test_missed_detections_also_apply_to_known_ids() -> None:
    sensor = replace(SENSOR, type="landmarks", p_detect=0.5)
    steps = _episode(sensor, steps=2000).steps
    seen = sum(len(s.obs or ()) for s in steps)
    assert seen / (3 * len(steps)) == pytest.approx(0.5, abs=0.03)
    assert all(s.detections is None for s in steps)
