"""visual_geometry.corner_detection: responses of images for which theory gives the answer."""

import math

import numpy as np
import pytest

from slam.core.image import Image
from slam.visual_geometry.corner_detection import (
    CIRCLE,
    eigenvalues,
    fast_response,
    gradients,
    harris_response,
    local_maxima,
    scale_response,
    strongest,
    structure_tensor,
)


def step_edge() -> Image:
    image = np.zeros((21, 21))
    image[:, 11:] = 100.0
    return image


def square_corner() -> Image:
    image = np.zeros((21, 21))
    image[10:, 10:] = 100.0
    return image


def test_gradient_of_a_ramp() -> None:
    rows, cols = np.mgrid[0:6, 0:7]
    gx, gy = gradients(3.0 * cols - 2.0 * rows)
    assert np.all(gx[:, 1:-1] == 3.0) and np.all(gy[1:-1, :] == -2.0)
    assert np.all(gx[:, 0] == 0.0) and np.all(gy[-1, :] == 0.0)


def test_eigenvalues_tell_flat_edge_and_corner_apart() -> None:
    flat = eigenvalues(structure_tensor(np.full((21, 21), 9.0), 1.5))
    assert flat[0].max() == 0.0 and flat[1].max() == 0.0
    low, high = eigenvalues(structure_tensor(step_edge(), 1.5))
    assert low[10, 10] == pytest.approx(0.0, abs=1e-9) and high[10, 10] > 100.0
    low, high = eigenvalues(structure_tensor(square_corner(), 1.5))
    assert low[10, 10] > 50.0


def test_harris_is_written_with_the_eigenvalues() -> None:
    rng = np.random.default_rng(1)
    tensor = structure_tensor(rng.integers(0, 256, (15, 15)).astype(float), 1.0)
    low, high = eigenvalues(tensor)
    expected = low * high - 0.05 * (low + high) ** 2
    assert np.allclose(harris_response(tensor, 0.05), expected, rtol=1e-9)
    assert harris_response(structure_tensor(step_edge(), 1.5))[10, 10] < 0.0
    assert harris_response(structure_tensor(square_corner(), 1.5))[10, 10] > 0.0


def test_the_quadratic_form_is_the_sum_of_squared_differences_of_a_ramp() -> None:
    rows, cols = np.mgrid[0:15, 0:15]
    tensor = structure_tensor(2.0 * cols + 1.0 * rows, 1.0)
    # Moving the window by d changes every value by g . d, so the mean square is (g . d)^2.
    a, b, c = tensor.xx[7, 7], tensor.xy[7, 7], tensor.yy[7, 7]
    dx, dy = 0.3, -0.8
    form = a * dx * dx + 2.0 * b * dx * dy + c * dy * dy
    assert form == pytest.approx((2.0 * dx + 1.0 * dy) ** 2)


def segment_test(image: Image, row: int, col: int, t: float, arc: int) -> bool:
    """The definition of Rosten & Drummond, written out."""
    around = [image[row + r, col + c] - image[row, col] for r, c in CIRCLE]
    return any(
        all(around[(start + k) % 16] > t for k in range(arc))
        or all(around[(start + k) % 16] < -t for k in range(arc))
        for start in range(16)
    )


def test_fast_response_is_the_largest_threshold_of_the_segment_test() -> None:
    image = np.random.default_rng(5).integers(0, 40, (16, 16)).astype(float)
    image[8:, 8:] += 120.0
    response = fast_response(image, 9)
    for row in range(3, 13):
        for col in range(3, 13):
            r = float(response[row, col])
            assert not segment_test(image, row, col, r, 9)
            if r > 0.0:
                assert segment_test(image, row, col, r - 0.5, 9)
    assert response[:3].max() == 0.0 and response[:, 13:].max() == 0.0


def test_fast_ignores_a_straight_edge_and_tiny_images() -> None:
    # 7 of the 16 pixels lie strictly on the far side of the edge next to the center.
    assert fast_response(step_edge(), 9).max() == 0.0
    assert fast_response(square_corner(), 9).max() == 100.0
    assert fast_response(np.zeros((6, 30))).shape == (6, 30)


def test_local_maxima_keep_one_pixel_of_a_plateau() -> None:
    response = np.zeros((7, 8))
    response[2, 2:4] = 5.0
    response[4, 6] = 9.0
    assert local_maxima(response, 1.0) == [(2, 2), (4, 6)]
    assert local_maxima(response, 6.0) == [(4, 6)]
    assert local_maxima(response, 1.0, margin=2) == [(2, 2)]
    assert local_maxima(response, 1.0, margin=4) == []
    assert strongest([(2, 2), (4, 6), (2, 3)], response, 2) == [(4, 6), (2, 2)]


def test_a_gaussian_blob_selects_its_own_scale() -> None:
    size, s0, amplitude = 61, 4.0, 200.0
    rows, cols = np.mgrid[0:size, 0:size] - size // 2
    blob = amplitude * np.exp(-(rows**2 + cols**2) / (2.0 * s0 * s0))
    sigmas = [2.0, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0]
    response = scale_response(blob, size // 2, size // 2, sigmas)
    assert min(range(7), key=lambda i: response[i]) == 3
    # sigma^2 * Laplacian = -2 A t s0^2 / (s0^2 + t)^2 with t = sigma^2, which is -A/2 at s0.
    for sigma, value in zip(sigmas, response, strict=True):
        t = sigma * sigma
        assert value == pytest.approx(-2.0 * amplitude * t * s0**2 / (s0**2 + t) ** 2, rel=0.03)


def test_a_disc_of_radius_r_selects_r_over_root_two() -> None:
    size, radius = 81, 9.0
    rows, cols = np.mgrid[0:size, 0:size] - size // 2
    disc = np.where(rows**2 + cols**2 <= radius**2, 1.0, 0.0)
    sigmas = [4.0 + 0.25 * k for k in range(20)]
    response = scale_response(disc, size // 2, size // 2, sigmas)
    best = min(range(len(sigmas)), key=lambda i: response[i])
    assert sigmas[best] == pytest.approx(radius / math.sqrt(2.0), abs=0.3)
