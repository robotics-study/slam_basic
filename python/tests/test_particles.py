"""Shared particle operations: closed forms of N_eff, the child counts of systematic
resampling, and the circular mean."""

import math

import pytest

from slam.core.particles import effective_sample_size, pose_statistics, systematic
from slam.core.types import Pose


def test_effective_sample_size_between_one_and_the_particle_count() -> None:
    assert effective_sample_size([0.25] * 4) == 4.0
    assert effective_sample_size([1.0, 0.0, 0.0, 0.0]) == 1.0
    # k of the particles share the weight equally: N_eff = k.
    assert effective_sample_size([0.5, 0.5, 0.0, 0.0]) == 2.0


@pytest.mark.parametrize("uniform", [0.0, 0.3, 0.999])
def test_systematic_gives_floor_or_ceiling_of_the_expected_children(uniform: float) -> None:
    weights = [0.42, 0.05, 0.13, 0.4]
    ancestors = systematic(weights, uniform)
    assert ancestors == sorted(ancestors) and len(ancestors) == 4
    for i, w in enumerate(weights):
        assert math.floor(4 * w) <= ancestors.count(i) <= math.ceil(4 * w)


def test_pose_statistics_average_the_heading_on_the_circle() -> None:
    poses = [Pose(0.0, 1.0, math.pi - 0.1), Pose(2.0, 1.0, -math.pi + 0.1)]
    mean, deviation = pose_statistics(poses, [0.5, 0.5])
    assert (mean.x, mean.y) == (1.0, 1.0)
    assert abs(mean.theta) == pytest.approx(math.pi)  # 0 without the circular mean
    assert deviation == pytest.approx([1.0, 0.0, 0.1])
