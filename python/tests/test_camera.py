"""Pinhole camera: hand-computed projections, visibility, noise statistics, descriptors."""

import math
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, grid_from
from episode_digest import episode_digest

from slam.core import se3
from slam.core.camera import (
    CameraSimulator,
    camera_pose,
    disparity,
    flip_bits,
    project,
)
from slam.core.points import (
    WALL_OFFSET,
    draw_descriptor,
    hamming,
    place_descriptors,
    place_points,
)
from slam.core.rng import Rng
from slam.core.sim import build_episode
from slam.core.types import (
    BoxPoints,
    CameraConfig,
    Feature,
    PointsConfig,
    Pose,
    Pose3,
    SensorConfig,
    Vec3,
    WallPoints,
)
from slam.demos.demo_common import episode_of
from slam.maps.loader import load_scenario

EXACT = CameraConfig(width=640, height=480, fx=400.0, fy=300.0, cx=320.0, cy=240.0,
                     depth_min=0.5, depth_max=10.0, sigma_pixel=0.0)
AT_ORIGIN = Pose3(se3.IDENTITY, (0.0, 0.0, 0.0))  # looks along world z
WORDS = (0xFFFFFFFF, 0, 0, 0, 0, 0, 0, 0x80000001)

Frame = tuple[tuple[Feature, ...], tuple[int, ...]]


def _clear(eye: Vec3, point: Vec3) -> bool:
    return False


def _frames(config: CameraConfig, points: tuple[Vec3, ...], n: int = 1,
            pose: Pose3 = AT_ORIGIN) -> list[Frame]:
    descriptors = None
    if config.descriptor_flip is not None:
        descriptors = place_descriptors(len(points), 42)
    simulator = CameraSimulator(config, points, descriptors, _clear, 42)
    return [simulator.observe(pose) for _ in range(n)]


def test_projection_by_hand() -> None:
    # The body stands at (1, 2) and faces +y; the camera sits 0.5 m above it. The point is
    # 2 m ahead, 0.5 m to the left and 0.5 m above the camera: (x, y, z) = (-0.5, -0.5, 2).
    camera = replace(EXACT, mount=(0.0, 0.0, 0.5, 0.0, 0.0, 0.0))
    pose = camera_pose(se3.lift(Pose(1.0, 2.0, math.pi / 2)), camera)
    assert se3.act_inverse(pose, (0.5, 4.0, 1.0)) == pytest.approx((-0.5, -0.5, 2.0), abs=1e-15)
    ((feature,), ids), = _frames(camera, ((0.5, 4.0, 1.0),), pose=pose)
    assert (feature.u, feature.v) == pytest.approx((220.0, 165.0), abs=1e-12)
    assert feature == Feature(feature.u, feature.v, id=0) and ids == (0,)
    # A point on the optical axis lands on the principal point.
    assert project(camera, (0.0, 0.0, 3.0)) == (320.0, 240.0)


def test_mount_offset_and_rotation() -> None:
    # Looking left (+90 deg yaw) from 1 m ahead of the body: world +y is the optical axis.
    camera = replace(EXACT, mount=(1.0, 0.0, 0.0, 0.0, 0.0, 90.0))
    pose = camera_pose(se3.lift(Pose(0.0, 0.0, 0.0)), camera)
    assert pose.t == (1.0, 0.0, 0.0)
    assert se3.act_inverse(pose, (1.0, 5.0, 0.0)) == pytest.approx((0.0, 0.0, 5.0), abs=1e-14)
    assert se3.act_inverse(pose, (2.0, 5.0, 0.0)) == pytest.approx((1.0, 0.0, 5.0), abs=1e-14)


def test_visibility_limits() -> None:
    points = (
        (0.0, 0.0, 0.5), (0.0, 0.0, 0.49),  # nearest depth: closed interval
        (0.0, 0.0, 10.0), (0.0, 0.0, 10.1), (0.0, 0.0, -2.0),
        (-1.6, 0.0, 2.0), (1.6, 0.0, 2.0),  # u = 0 is inside, u = width is not
        (0.0, -1.6, 2.0), (0.0, 1.6, 2.0),  # v = 0 is inside, v = height is not
    )
    ((_, ids),) = _frames(EXACT, points)
    assert ids == (0, 2, 5, 7)


def test_walls_hide_points() -> None:
    grid = grid_from(["......", "......", "...#..", "......", "......"])
    # The camera at (1.5, 2.5) faces +x; the wall cell covers x 3..4, y 2..3.
    points = PointsConfig(listed=((2.99, 2.5, 0.0), (5.0, 2.5, 0.0), (5.0, 4.5, 0.0)))
    sensor = SensorConfig(type="beam", range_max=1.0, sigma_range=0.0, beams=2, fov_deg=10.0)

    def seen(camera: CameraConfig) -> tuple[tuple[Feature, ...], tuple[int, ...]]:
        episode = build_episode(grid, [], 1.0, sensor, None, 0.0, 0.0, 1, camera=camera,
                                points=points, poses3=((1.5, 2.5, 0.0, 0.0, 0.0, 0.0),))
        step = episode.steps[0]
        assert step.features is not None and step.feature_ids is not None
        return step.features, step.feature_ids

    assert seen(EXACT)[1] == (0, 2)
    # A right camera 1.2 m to the right (y = 1.3) sees point 0 but not point 2, which the
    # wall hides from there.
    features, ids = seen(replace(EXACT, baseline=1.2, width=2000, cx=1000.0))
    assert ids == (0, 2)
    assert features[0].u_right == pytest.approx(1000.0 - 400.0 * 1.2 / 1.49, abs=1e-9)
    assert features[1].u_right is None


def test_stereo_geometry() -> None:
    camera = replace(EXACT, baseline=0.2)
    (((feature,), _),) = _frames(camera, ((0.3, 0.1, 4.0),))
    assert disparity(camera, 4.0) == pytest.approx(20.0)
    assert feature.u_right == pytest.approx(feature.u - 20.0, abs=1e-12)
    # The right column equals the projection into a camera moved by the baseline.
    assert feature.u_right == pytest.approx(project(camera, (0.1, 0.1, 4.0))[0], abs=1e-12)
    # At the left border the right image has already lost the point.
    (((border,), _),) = _frames(camera, ((-3.1, 0.0, 4.0),))
    assert border.u == pytest.approx(10.0) and border.u_right is None


def test_zero_noise_limit_reproduces_the_projection_on_a_scenario() -> None:
    scenario = load_scenario(SCENARIO_DIR / "room03_camera_loop.yaml")
    assert scenario.camera is not None
    camera = replace(scenario.camera, sigma_pixel=0.0, p_outlier=0.0, false_rate=0.0,
                     descriptor_flip=0.0)
    episode = episode_of(replace(scenario, camera=camera))
    assert episode.points is not None and episode.descriptors is not None
    n = 0
    for step in episode.steps:
        assert step.camera_gt is not None and step.gt3 is None
        for f, true_id in zip(step.features or (), step.feature_ids or (), strict=True):
            assert f.id == true_id
            p = se3.act_inverse(step.camera_gt, episode.points[true_id])
            assert (f.u, f.v) == project(camera, p)
            assert f.u_right is None or f.u_right == f.u - disparity(camera, p[2])
            assert f.descriptor == episode.descriptors[true_id]
            n += 1
    assert n > 1000


def test_empirical_rates_and_pixel_noise() -> None:
    n = 5000
    camera = replace(EXACT, sigma_pixel=1.5, p_detect=0.7, p_outlier=0.2, false_rate=2.0,
                     baseline=0.2)
    points = ((0.0, 0.0, 4.0), (0.5, 0.3, 4.0))
    exact = [project(camera, p) for p in points]
    frames = _frames(camera, points, n)
    labeled = [(f, i) for fs, ids in frames for f, i in zip(fs, ids, strict=True)]
    matched = [(f, i) for f, i in labeled if f.id is not None]
    false = [f for f, _ in labeled if f.id is None]
    outliers = [f for f, i in matched if i < 0]
    inliers = [(f, i) for f, i in matched if i >= 0]
    assert len(matched) / (2 * n) == pytest.approx(0.7, abs=0.02)
    assert len(outliers) / len(matched) == pytest.approx(0.2, abs=0.02)
    assert len(false) / n == pytest.approx(2.0, abs=0.08)
    # Outliers and false features are uniform over the image and have no right column.
    for spurious in (outliers, false):
        assert all(f.u_right is None and 0 <= f.u < 640 and 0 <= f.v < 480 for f in spurious)
        assert sum(f.u for f in spurious) / len(spurious) == pytest.approx(320.0, abs=16.0)
        assert sum(f.v for f in spurious) / len(spurious) == pytest.approx(240.0, abs=12.0)
    errors = [
        [f.u - exact[i][0] for f, i in inliers],
        [f.v - exact[i][1] for f, i in inliers],
        [f.u_right - (exact[i][0] - 20.0) for f, i in inliers if f.u_right is not None],
    ]
    for e in errors:
        assert sum(e) / len(e) == pytest.approx(0.0, abs=0.08)
        assert math.sqrt(sum(x * x for x in e) / len(e)) == pytest.approx(1.5, rel=0.04)


def test_noise_that_leaves_the_image_drops_the_observation() -> None:
    # u = 0 exactly: half of the noisy pixels fall outside.
    frames = _frames(replace(EXACT, sigma_pixel=1.0), ((-1.6, 0.0, 2.0),), 4000)
    assert sum(len(f) for f, _ in frames) / 4000 == pytest.approx(0.5, abs=0.03)
    # The same at the left border of the right image: the feature stays, u_right does not.
    camera = replace(EXACT, sigma_pixel=1.0, baseline=0.2)
    features = [f for fs, _ in _frames(camera, ((-3.0, 0.0, 4.0),), 4000) for f in fs]
    assert len(features) == 4000
    lost = sum(f.u_right is None for f in features) / 4000
    assert lost == pytest.approx(0.5, abs=0.03)


def test_hidden_ids_are_shuffled() -> None:
    points = tuple((0.1 * k, 0.0, 4.0) for k in range(4))
    frames = _frames(replace(EXACT, ids_given=False), points, 3000)
    assert all(f.id is None for fs, _ in frames for f in fs)
    assert all(sorted(ids) == [0, 1, 2, 3] for _, ids in frames)
    first = [ids[0] for _, ids in frames]
    assert all(first.count(k) / 3000 == pytest.approx(0.25, abs=0.035) for k in range(4))
    for fs, ids in frames[:20]:
        for f, i in zip(fs, ids, strict=True):
            assert f.u == project(EXACT, points[i])[0]


def test_flip_bits_flips_each_bit_independently() -> None:
    rng = Rng(7)
    n = 4000
    counts = [0] * 256
    for _ in range(n):
        for word_index, word in enumerate(flip_bits(rng, (0,) * 8, 0.1)):
            for bit in range(32):
                counts[32 * word_index + bit] += (word >> bit) & 1
    assert sum(counts) / (256 * n) == pytest.approx(0.1, abs=0.002)
    # Every single position, 5 standard deviations.
    assert all(c / n == pytest.approx(0.1, abs=0.025) for c in counts)
    untouched = Rng(7)
    assert flip_bits(untouched, WORDS, 0.0) == WORDS
    assert untouched.next_u64() == Rng(7).next_u64()


def test_descriptor_distances() -> None:
    assert hamming(WORDS, (0,) * 8) == 34
    points = tuple((0.05 * k, 0.0, 4.0) for k in range(40))
    camera = replace(EXACT, descriptor_flip=0.05, false_rate=3.0)
    (a, _), (b, _) = _frames(camera, points, 2)
    first = {f.id: f.descriptor for f in a if f.id is not None and f.descriptor is not None}
    second = {f.id: f.descriptor for f in b if f.id is not None and f.descriptor is not None}
    same = [hamming(first[i], second[i]) for i in first]
    other = [hamming(first[i], second[j]) for i in first for j in second if i != j]
    assert sum(same) / len(same) == pytest.approx(256 * 2 * 0.05 * 0.95, abs=3.0)
    assert sum(other) / len(other) == pytest.approx(128.0, abs=2.0)
    assert max(same) < min(other)
    assert all(f.descriptor is not None for f in a if f.id is None)


def test_descriptor_words_are_random_bits() -> None:
    rng = Rng(9)
    ones = sum(hamming(draw_descriptor(rng), (0,) * 8) for _ in range(500))
    assert ones / (500 * 256) == pytest.approx(0.5, abs=0.007)


def test_wall_points_lie_in_front_of_faces() -> None:
    # One occupied cell in the middle: exactly four faces, all used.
    grid = grid_from(["...", ".#.", "..."])
    config = PointsConfig(walls=WallPoints(400, 0.5, 1.5))
    points = place_points(config, grid, 3)
    assert len(points) == 400
    d = WALL_OFFSET
    sides = [0] * 4
    for x, y, z in points:
        assert 0.5 <= z < 1.5
        on = [abs(y - (2.0 + d)) < 1e-12, abs(y - (1.0 - d)) < 1e-12,
              abs(x - (1.0 - d)) < 1e-12, abs(x - (2.0 + d)) < 1e-12]
        assert on.count(True) == 1
        sides[on.index(True)] += 1
        along = x if on.index(True) < 2 else y
        assert 1.0 <= along <= 2.0
    assert all(70 < n < 130 for n in sides)


def test_point_order_and_box() -> None:
    grid = grid_from(["...", ".#.", "..."])
    box = BoxPoints(200, (0.0, 1.0, 2.0), (1.0, 3.0, 2.5))
    config = PointsConfig(listed=((9.0, 9.0, 9.0),), walls=WallPoints(5, 0.0, 1.0), box=box)
    points = place_points(config, grid, 3)
    assert len(points) == 206 and points[0] == (9.0, 9.0, 9.0)
    # Points added later in the list leave the earlier ones where they were.
    assert place_points(replace(config, box=None), grid, 3) == points[:6]
    for p in points[6:]:
        assert all(lo <= v < hi for v, lo, hi in zip(p, box.low, box.high, strict=True))


def test_walls_need_a_face() -> None:
    config = PointsConfig(walls=WallPoints(5, 0.0, 1.0))
    with pytest.raises(ValueError, match="wall next to free space"):
        place_points(config, grid_from(["...", "..."]), 1)


def test_camera_needs_points() -> None:
    sensor = SensorConfig(type="beam", range_max=1.0, sigma_range=0.0, beams=2, fov_deg=10.0)
    with pytest.raises(ValueError, match="camera needs points"):
        build_episode(grid_from(["..."]), [(0.5, 0.5), (1.5, 0.5)], 1.0, sensor, None, 0.0,
                      0.0, 1, camera=EXACT)


def test_camera_does_not_disturb_the_other_inputs() -> None:
    scenario = load_scenario(SCENARIO_DIR / "room03_camera_loop.yaml")
    plain = episode_of(replace(scenario, camera=None, points=None))
    full = episode_of(scenario)
    assert [replace(s, features=None, feature_ids=None, camera_gt=None) for s in full.steps] == [
        *plain.steps
    ]
    assert plain.points is None and plain.descriptors is None
    assert episode_digest(plain) != episode_digest(full)


def test_listed_poses_define_the_body_motion() -> None:
    episode = episode_of(load_scenario(SCENARIO_DIR / "room03_two_views.yaml"))
    first, second = episode.steps
    assert (second.gt.x, second.gt.y) == (2.8, 1.52)
    assert second.gt.theta == pytest.approx(math.radians(84.0))
    assert second.gt3 is not None and second.gt3.t == (2.8, 1.52, 0.03)
    assert second.gt3.r == se3.from_rpy(math.radians(1.0), math.radians(-2.0), math.radians(84.0))
    assert first.odom is None and second.odom is not None
