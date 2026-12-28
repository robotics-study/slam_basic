"""visual_geometry.dlt and visual_geometry.camera_model, and the Jacobians of core.camera."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.camera import back_project, pose_jacobian, project, projection_jacobian
from slam.core.rng import Rng
from slam.core.types import CameraConfig, Point, Pose3, Vec3
from slam.visual_geometry.camera_model import (
    Distortion,
    Intrinsics,
    board_corners,
    board_pose,
    calibrate,
    distort,
    distortion_jacobian,
    intrinsics_from_homographies,
    observe_board,
    radius_limit,
    to_pixel,
    undistort,
)
from slam.visual_geometry.dlt import homography, normalized, normalizing_transform, transfer

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=410.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=0.5,
)  # fmt: skip
LENS = Distortion(-0.25, 0.06, 0.001, -0.002)
K = Intrinsics(420.0, 415.0, 325.0, 238.0)
CORNERS = board_corners(8, 6, 0.1)
VIEWS = [
    se3.from_degrees(v)
    for v in (
        (0.05, 0.0, 1.0, 25.0, 0.0, 0.0),
        (-0.1, 0.05, 1.1, 0.0, 30.0, 5.0),
        (0.0, -0.1, 1.0, -30.0, 10.0, 0.0),
        (0.1, 0.0, 1.2, 5.0, -35.0, -10.0),
        (0.0, 0.0, 0.9, 20.0, 20.0, 30.0),
    )
]


def test_projection_jacobians_against_differences() -> None:
    p, h = (0.4, -0.3, 2.0), 1e-6
    j = np.array(projection_jacobian(CAMERA, p))
    jp = np.array(pose_jacobian(CAMERA, p))
    for k in range(3):
        d = [h if i == k else 0.0 for i in range(3)]
        hi = project(CAMERA, (p[0] + d[0], p[1] + d[1], p[2] + d[2]))
        lo = project(CAMERA, (p[0] - d[0], p[1] - d[1], p[2] - d[2]))
        assert (np.array(hi) - np.array(lo)) / (2 * h) == pytest.approx(j[:, k], abs=1e-6)
    camera = se3.from_degrees((1.0, 2.0, 3.0, 10.0, 20.0, 30.0))
    world = se3.act(camera, p)
    for k in range(6):
        d6 = [h if i == k else 0.0 for i in range(6)]

        def pixel(s: float, d6: list[float] = d6) -> np.ndarray:
            step = se3.se3_exp(
                (s * d6[0], s * d6[1], s * d6[2]), (s * d6[3], s * d6[4], s * d6[5])
            )
            return np.array(project(CAMERA, se3.act_inverse(se3.compose(camera, step), world)))

        assert (pixel(1) - pixel(-1)) / (2 * h) == pytest.approx(jp[:, k], abs=1e-6)
    x, y, z = back_project(CAMERA, *project(CAMERA, p))
    assert (x, y, z) == pytest.approx((0.2, -0.15, 1.0), abs=1e-15)


def test_projection_example_of_the_page() -> None:
    camera = CameraConfig(
        width=640, height=480, fx=400.0, fy=400.0, cx=320.0, cy=240.0, depth_min=0.1,
        depth_max=9.0, sigma_pixel=0.0,
    )  # fmt: skip
    p = (0.5, -0.25, 2.0)
    assert project(camera, p) == (420.0, 190.0)
    assert projection_jacobian(camera, p) == [[200.0, 0.0, -50.0], [0.0, 200.0, 25.0]]
    # k1 = -0.2: r^2 = 0.078125, factor 0.984375.
    x, y = distort(Distortion(k1=-0.2), 0.25, -0.125)
    assert (x, y) == (0.24609375, -0.123046875)


def test_distortion_jacobian_and_inverse() -> None:
    h = 1e-6
    for x, y in ((0.0, 0.0), (0.3, -0.2), (-0.5, 0.4), (0.6, 0.5)):
        xx, xy, yy = distortion_jacobian(LENS, x, y)
        dx = np.subtract(distort(LENS, x + h, y), distort(LENS, x - h, y)) / (2 * h)
        dy = np.subtract(distort(LENS, x, y + h), distort(LENS, x, y - h)) / (2 * h)
        assert dx == pytest.approx((xx, xy), abs=1e-9)
        assert dy == pytest.approx((xy, yy), abs=1e-9)
        assert undistort(LENS, *distort(LENS, x, y)) == pytest.approx((x, y), abs=1e-12)


def test_radius_limit_is_where_the_radius_stops_growing() -> None:
    assert radius_limit(Distortion()) == math.inf
    assert radius_limit(Distortion(k1=0.1)) == math.inf
    assert radius_limit(Distortion(k1=0.1, k2=0.1)) == math.inf
    assert radius_limit(Distortion(k1=-0.3, k2=0.2)) == math.inf
    assert radius_limit(Distortion(k1=-0.3)) == pytest.approx(math.sqrt(1 / 0.9))
    for lens in (Distortion(k1=-0.5, k2=0.1), Distortion(k1=0.1, k2=-0.2)):
        r = radius_limit(lens)
        assert distortion_jacobian(lens, r, 0.0)[0] == pytest.approx(0.0, abs=1e-12)
        assert distort(lens, 0.99 * r, 0.0)[0] < distort(lens, r, 0.0)[0]


def test_undistort_outside_the_lens_region() -> None:
    lens = Distortion(k1=-0.3)
    edge = distort(lens, radius_limit(lens), 0.0)[0]
    assert undistort(lens, 0.999 * edge, 0.0) is not None
    assert undistort(lens, 1.05 * edge, 0.0) is None
    assert undistort(lens, 3.0, 2.0) is None


def test_normalization() -> None:
    points = [(100.0, 200.0), (300.0, 250.0), (120.0, 400.0)]
    out = np.array(normalized(points, normalizing_transform(points)))
    assert out.mean(axis=0) == pytest.approx((0, 0), abs=1e-15)
    assert np.linalg.norm(out, axis=1).mean() == pytest.approx(math.sqrt(2), abs=1e-15)
    assert normalizing_transform([(1.0, 1.0)] * 3) == (1.0, 1.0, 1.0)


def test_homography_from_four_exact_pairs() -> None:
    h = (1.2, 0.1, 30.0, -0.2, 0.9, 40.0, 1e-3, 2e-3, 1.0)
    square: list[Point] = [(0.0, 0.0), (100.0, 0.0), (100.0, 80.0), (0.0, 80.0)]
    found = homography(square, [transfer(h, p) for p in square])
    assert np.array(found) / found[8] == pytest.approx(np.array(h), rel=1e-10)
    # Overall sign: positive depth at the first point, whichever way the null vector points.
    assert found[8] > 0.0
    flipped = homography(square, [transfer(h, p) for p in reversed(square)])
    assert flipped[8] > 0.0


def test_zhang_closed_form_is_exact_without_distortion() -> None:
    maps = [
        homography(CORNERS, observe_board(K, Distortion(), v, CORNERS, 0.0, Rng(1))) for v in VIEWS
    ]
    for count in (2, 3, 5):
        found = intrinsics_from_homographies(maps[:count])
        assert found is not None
        assert (found.fx, found.fy, found.cx, found.cy) == pytest.approx((420, 415, 325, 238))
        pose = board_pose(found, maps[0])
        assert pose.r == pytest.approx(VIEWS[0].r, abs=1e-9)
        assert pose.t == pytest.approx(VIEWS[0].t, abs=1e-9)


def test_board_pose_puts_the_board_in_front() -> None:
    h = homography(CORNERS, observe_board(K, Distortion(), VIEWS[1], CORNERS, 0.0, Rng(1)))
    negated = (-h[0], -h[1], -h[2], -h[3], -h[4], -h[5], -h[6], -h[7], -h[8])
    assert board_pose(K, negated).t == pytest.approx(VIEWS[1].t, abs=1e-9)


def test_parallel_planes_do_not_determine_the_camera() -> None:
    """Zhang, Sec. 3.3 (degenerate configurations)."""
    parallel = [
        se3.compose(VIEWS[0], Pose3(se3.from_rpy(0, 0, turn), shift))
        for turn, shift in ((0.0, (0.0, 0.0, 0.0)), (0.4, (0.1, 0.0, 0.0)), (1.0, (0.0, 0.1, 0.0)))
    ]
    maps = [
        homography(CORNERS, observe_board(K, Distortion(), v, CORNERS, 0.0, Rng(1)))
        for v in parallel
    ]
    found = intrinsics_from_homographies(maps)
    assert found is None or abs(found.fx - 420.0) > 1.0
    frontal = Pose3(se3.IDENTITY, (0.0, 0.0, 1.0))
    exact = (420.0, 0.0, 325.0, 0.0, 415.0, 238.0, 0.0, 0.0, 1.0)
    assert intrinsics_from_homographies([exact, exact]) is None
    views = [observe_board(K, Distortion(), frontal, CORNERS, 0.0, Rng(1))] * 2
    assert calibrate(CORNERS, views) is None


def test_calibration_recovers_the_camera_with_its_lens() -> None:
    lens = Distortion(-0.25, 0.06)
    exact = calibrate(CORNERS, [observe_board(K, lens, v, CORNERS, 0.0, Rng(1)) for v in VIEWS])
    assert exact is not None
    assert (exact.intrinsics.fx, exact.intrinsics.fy) == pytest.approx((420, 415), abs=1e-5)
    assert (exact.distortion.k1, exact.distortion.k2) == pytest.approx((-0.25, 0.06), abs=1e-6)
    assert exact.rms < 1e-6

    truth = np.array([420.0, 415.0, 325.0, 238.0, -0.25, 0.06])
    normalized_errors = []
    for seed in range(6):
        rng = Rng(seed)
        found = calibrate(CORNERS, [observe_board(K, lens, v, CORNERS, 0.3, rng) for v in VIEWS])
        assert found is not None
        assert found.rms == pytest.approx(0.3, rel=0.12)
        i, d = found.intrinsics, found.distortion
        value = np.array([i.fx, i.fy, i.cx, i.cy, d.k1, d.k2])
        normalized_errors.append((value - truth) / np.array(found.sigma))
        # Ignoring the lens biases the closed form far beyond the noise.
        assert abs(found.closed_form.fx - 420.0) > 10 * abs(i.fx - 420.0) or (
            abs(found.closed_form.fx - 420.0) > 5.0
        )
    z = np.array(normalized_errors)
    assert np.abs(z).max() < 4.0
    assert 0.5 < math.sqrt((z**2).mean()) < 1.6


def test_too_few_measurements_have_no_covariance() -> None:
    """Two views of four corners: 16 equations for 18 unknowns."""
    corners = board_corners(2, 2, 0.3)
    views = [observe_board(K, Distortion(), v, corners, 0.0, Rng(1)) for v in VIEWS[:2]]
    assert calibrate(corners, views) is None


def test_to_pixel_without_lens_is_the_pinhole_model() -> None:
    p: Vec3 = (0.4, -0.3, 2.0)
    k = Intrinsics(CAMERA.fx, CAMERA.fy, CAMERA.cx, CAMERA.cy)
    assert to_pixel(k, Distortion(), p) == pytest.approx(project(CAMERA, p), abs=1e-13)
