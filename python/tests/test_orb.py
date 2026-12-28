"""visual_geometry.orb and visual_geometry.feature_matching."""

import math

import numpy as np
import pytest

from slam.core.image import gaussian_window, smoothed
from slam.core.matching import match
from slam.core.points import hamming
from slam.core.render import Light, mosaic, render
from slam.core.rng import Rng
from slam.core.se3 import IDENTITY, from_rpy
from slam.core.types import CameraConfig, Pose3
from slam.visual_geometry import orb
from slam.visual_geometry.feature_matching import Judged, judge, room_corner

CAMERA = CameraConfig(
    width=240, height=180, fx=200.0, fy=200.0, cx=120.0, cy=90.0, depth_min=0.1, depth_max=20.0,
    sigma_pixel=0.0,
)  # fmt: skip


def test_pattern_stays_inside_the_patch() -> None:
    pattern = orb.brief_pattern()
    assert len(pattern) == 256
    assert max(x * x + y * y for p in pattern for x, y in (p[:2], p[2:])) <= 14 * 14
    for turn in range(orb.BINS):
        for p in orb.rotated_pattern(pattern, turn):
            assert max(abs(c) for c in p) <= 15
    assert orb.rotated_pattern(pattern, 0) == pattern
    quarter = orb.rotated_pattern([(3, 0, 0, 5)], 15)
    assert quarter == [(-3, 0, 0, -5)]


def test_orientation_points_to_the_bright_side() -> None:
    rows, cols = np.mgrid[0:41, 0:41]
    for angle in (0.0, 0.7, -2.4):
        ramp = 100.0 + (cols - 20) * math.cos(angle) + (rows - 20) * math.sin(angle)
        assert orb.orientation(ramp, 20, 20) == pytest.approx(angle, abs=1e-9)
    assert orb.angle_bin(0.0) == 0
    assert orb.angle_bin(-math.pi) == orb.angle_bin(math.pi) == 15
    assert orb.angle_bin(-0.21) == 29


def test_steering_undoes_a_rotation_of_the_image() -> None:
    image = mosaic(61, 61, 60, Rng(8))
    turned = np.rot90(image, -1).copy()  # clockwise, which is +90 degrees with v down
    a = smoothed(image, gaussian_window(2.0))
    b = smoothed(turned, gaussian_window(2.0))
    angle = orb.orientation(image, 30, 30)
    after = orb.orientation(turned, 30, 30)
    assert math.cos(after - angle - math.pi / 2.0) == pytest.approx(1.0)
    turn = orb.angle_bin(angle)
    upright = orb.describe(a, 30, 30, 0)
    assert hamming(upright, orb.describe(b, 30, 30, 0)) > 60
    # 90 degrees lie between two of the 30 rotations, so some bits still differ.
    steered = min(hamming(orb.describe(a, 30, 30, turn), orb.describe(b, 30, 30, t % 30))
                  for t in (turn + 7, turn + 8))  # fmt: skip
    assert steered < 30


def test_a_descriptor_ignores_gain_and_offset() -> None:
    image = smoothed(mosaic(41, 41, 40, Rng(2)), gaussian_window(2.0))
    assert orb.describe(image, 20, 20, 4) == orb.describe(0.5 * image + 10.0, 20, 20, 4)


def test_quota_follows_the_areas() -> None:
    quota = orb.features_per_level(orb.OrbOptions(count=300, levels=4, scale=1.2))
    assert quota == [119, 83, 58, 40]
    assert orb.features_per_level(orb.OrbOptions(count=50, levels=1)) == [50]


def views(repeated: bool, second: Pose3) -> tuple[Judged, int]:
    rng = Rng(3)
    scene = room_corner(rng, repeated)
    first = Pose3(IDENTITY, (0.0, 0.0, 0.0))
    images = [render(scene, CAMERA, p, Light(sigma=3.0), rng) for p in (first, second)]
    a, b = (orb.extract(image, orb.OrbOptions()) for image in images)
    pairs = match([f.descriptor for f in a], [f.descriptor for f in b])
    return judge(scene, CAMERA, first, second, a, b, pairs), len(pairs)


def test_matches_of_two_views_against_the_truth() -> None:
    second = Pose3(from_rpy(0.0, -0.12, 0.0), (0.4, 0.0, 0.1))
    good, n = views(False, second)
    assert len(good.correct) == n and n > 80
    assert sum(good.correct) / n > 0.85
    assert good.visible >= good.possible >= sum(good.correct)
    bad, m = views(True, second)
    assert sum(bad.correct) / m < 0.75  # the tiles look alike


def test_features_are_reported_on_level_zero() -> None:
    image = mosaic(120, 90, 50, Rng(6))
    found = orb.extract(image, orb.OrbOptions(count=80, levels=3))
    assert {f.level for f in found} == {0, 1, 2}
    assert all(0.0 < f.u < 120.0 and 0.0 < f.v < 90.0 for f in found)
    responses = [f.response for f in found if f.level == 0]
    assert responses == sorted(responses, reverse=True)
    plain = orb.extract(image, orb.OrbOptions(count=80, levels=3, oriented=False))
    assert [f.u for f in plain] == [f.u for f in found]
    assert [f.descriptor for f in plain] != [f.descriptor for f in found]
