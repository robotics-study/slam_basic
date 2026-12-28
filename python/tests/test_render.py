"""core.image and core.render: filters with known results, and pictures whose geometry can
be computed by hand."""

import math

import numpy as np
import pytest

from slam.core.camera import project
from slam.core.image import Image, bilinear, gaussian_window, pyramid, resized, smoothed, to_bytes
from slam.core.render import (
    BACKGROUND,
    Facet,
    Light,
    corresponding_pixel,
    mosaic,
    render,
    surface_point,
    tiled,
)
from slam.core.rng import Rng
from slam.core.se3 import IDENTITY, act_inverse, so3_exp
from slam.core.types import CameraConfig, Pose3

CAMERA = CameraConfig(
    width=80, height=60, fx=60.0, fy=60.0, cx=40.0, cy=30.0, depth_min=0.1, depth_max=9.0,
    sigma_pixel=0.0,
)  # fmt: skip
AT_ORIGIN = Pose3(IDENTITY, (0.0, 0.0, 0.0))
X, Y, AWAY = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)


def wall(depth: float, texture: Image, half: float = 4.0) -> Facet:
    return Facet((-half, -half, depth), X, Y, 2.0 * half, 2.0 * half, texture)


def test_window_is_a_gaussian() -> None:
    assert gaussian_window(0.0) == (1,)
    window = gaussian_window(2.0)
    assert len(window) == 7 and window[0] == 1024
    assert window[2] == round(1024.0 * math.exp(-0.5))


def test_smoothing_keeps_constants_and_adds_variances() -> None:
    flat = np.full((9, 11), 37.0)
    assert np.array_equal(smoothed(flat, gaussian_window(1.5)), flat)
    impulse = np.zeros((41, 41))
    impulse[20, 20] = 1.0
    twice = smoothed(smoothed(impulse, gaussian_window(1.5)), gaussian_window(2.0))
    once = smoothed(impulse, gaussian_window(2.5))
    assert float(np.max(np.abs(twice - once))) < 2e-4
    assert once.sum() == pytest.approx(1.0)


def test_bilinear_hits_the_centers_and_is_constant_outside() -> None:
    image = np.array([[0.0, 10.0], [20.0, 30.0]])
    u, v = np.array([0.5, 1.0, 1.5, -3.0, 9.0]), np.array([0.5, 1.0, 0.5, -3.0, 9.0])
    assert bilinear(image, u, v).tolist() == [0.0, 15.0, 10.0, 0.0, 30.0]


def test_pyramid_shrinks_every_level() -> None:
    image = mosaic(60, 40, 12, Rng(1))
    levels = pyramid(image, 3, 1.2)
    assert [level.shape for level in levels] == [(40, 60), (33, 50), (28, 42)]
    assert np.array_equal(resized(image, 60, 40), image)
    assert to_bytes(np.array([-4.0, 1.5, 300.0])).tolist() == [0.0, 2.0, 255.0]


def test_textures_are_bytes_and_tiles_repeat() -> None:
    tile = mosaic(8, 6, 5, Rng(3))
    assert tile.min() >= 0.0 and tile.max() <= 255.0 and np.array_equal(tile, np.floor(tile))
    wide = tiled(tile, 3, 2)
    assert wide.shape == (12, 24)
    assert np.array_equal(wide[6:, 8:16], tile)


def test_a_wall_shows_its_texture_at_the_projected_place() -> None:
    texture = np.zeros((8, 8))
    texture[:, 4:] = 200.0  # the edge lies in the plane x = 0
    image = render((wall(2.0, texture, 8.0),), CAMERA, AT_ORIGIN, Light(), Rng(0))
    # Bilinear sampling of a texture of 2 m wide cells blurs the edge over 2 m, 60 pixels.
    assert image[30, 0] == 0.0 and image[30, 79] == 200.0
    assert image[30, 39] + image[30, 40] == pytest.approx(200.0, abs=1.0)
    assert np.array_equal(image[10], image[50])


def test_the_nearer_facet_wins_and_the_rest_is_background() -> None:
    far, near = np.full((2, 2), 50.0), np.full((2, 2), 220.0)
    box = Facet((-0.25, -0.25, 1.0), X, Y, 0.5, 0.5, near)
    behind = Facet((-0.5, -0.5, -1.0), X, Y, 1.0, 1.0, near)
    image = render((box, wall(2.0, far, 1.0), behind), CAMERA, AT_ORIGIN, Light(), Rng(0))
    # The box covers 30 pixels around the center and the wall 60.
    assert image[30, 40] == image[30, 26] == image[16, 40] == 220.0
    assert image[30, 24] == image[1, 40] == 50.0
    assert image[30, 9] == image[30, 70] == BACKGROUND


def test_light_and_noise() -> None:
    scene = (wall(2.0, np.full((2, 2), 100.0)),)
    lit = render(scene, CAMERA, AT_ORIGIN, Light(1.5, -20.0), Rng(0))
    assert np.array_equal(lit, np.full((60, 80), 130.0))
    noisy = render(scene, CAMERA, AT_ORIGIN, Light(sigma=6.0), Rng(4)) - 100.0
    # 4800 pixels: the deviation of the mean is 0.09 and that of the sample deviation 0.06.
    assert abs(noisy.mean()) < 0.4
    assert noisy.std() == pytest.approx(6.0, abs=0.3)


def test_words_are_the_draws_one_by_one() -> None:
    a, b = Rng(77), Rng(77)
    assert a.words(5).tolist() == [b.next_u64() for _ in range(5)]
    assert a.next_u64() == b.next_u64()


def test_correspondence_is_the_projection_of_the_surface_point() -> None:
    scene = (wall(2.0, np.zeros((2, 2))),)
    second = Pose3(so3_exp((0.02, -0.1, 0.05)), (0.3, 0.05, 0.2))
    point = surface_point(scene, CAMERA, AT_ORIGIN, (50.0, 20.0))
    assert point is not None
    assert point == pytest.approx((2.0 / 6.0, -2.0 / 6.0, 2.0))
    seen = corresponding_pixel(scene, CAMERA, AT_ORIGIN, second, (50.0, 20.0))
    assert seen == pytest.approx(project(CAMERA, act_inverse(second, point)))


def test_no_correspondence_for_hidden_and_unseen_points() -> None:
    flat = np.zeros((2, 2))
    back = wall(2.0, flat, 2.0)
    pillar = Facet((0.1, -1.0, 1.0), X, Y, 0.2, 2.0, flat)
    scene = (back, pillar)
    center = (40.5, 30.5)
    right = Pose3(IDENTITY, (0.4, 0.0, 0.0))
    assert corresponding_pixel((back,), CAMERA, AT_ORIGIN, right, center) is not None
    assert corresponding_pixel(scene, CAMERA, AT_ORIGIN, right, center) is None  # hidden
    far_right = Pose3(IDENTITY, (1.9, 0.0, 0.0))
    assert corresponding_pixel(scene, CAMERA, AT_ORIGIN, far_right, center) is None  # outside
    beyond = Pose3(IDENTITY, (0.0, 0.0, 3.0))
    assert corresponding_pixel(scene, CAMERA, AT_ORIGIN, beyond, center) is None  # behind
    empty = (Facet((5.0, 5.0, 2.0), X, AWAY, 1.0, 1.0, flat),)
    assert surface_point(empty, CAMERA, AT_ORIGIN, center) is None
    assert corresponding_pixel(empty, CAMERA, AT_ORIGIN, right, center) is None
