"""Small grayscale images: smoothing, sampling and pyramids.

An image is an array of rows with values 0 ... 255. Pixel (r, c) covers the square
[c, c + 1) x [r, r + 1) of the image plane, so its center has the coordinates u = c + 0.5,
v = r + 0.5. Filter weights are integers and pixels are bytes, so every sum is exact and
the languages agree bit by bit. C++ mirror: core/image.hpp.
"""

from __future__ import annotations

import math

import numpy as np
from numpy.typing import NDArray

Image = NDArray[np.float64]

# Resolution of the integer weights of a Gaussian window.
_UNIT = 1024.0


def gaussian_window(sigma: float) -> tuple[int, ...]:
    """Integer weights w[0] ... w[r] at the distances 0 ... r from the center, r = ceil(3
    sigma), proportional to a Gaussian up to rounding."""
    if sigma <= 0.0:
        return (1,)
    radius = math.ceil(3.0 * sigma)
    return tuple(
        math.floor(_UNIT * math.exp(-(k * k) / (2.0 * sigma * sigma)) + 0.5)
        for k in range(radius + 1)
    )


def _along(image: Image, window: tuple[int, ...], axis: int) -> Image:
    n = image.shape[axis]
    at = np.arange(n)
    out = float(window[0]) * image
    for k in range(1, len(window)):
        before = np.take(image, np.maximum(at - k, 0), axis=axis)
        after = np.take(image, np.minimum(at + k, n - 1), axis=axis)
        out = out + float(window[k]) * (before + after)
    return out


def smoothed(image: Image, window: tuple[int, ...]) -> Image:
    """The weighted mean over the window, columns after rows. Beyond the border the image
    continues with its border value."""
    total = float(window[0] + 2 * sum(window[1:]))
    return _along(_along(image, window, 1), window, 0) / (total * total)


def to_bytes(image: Image) -> Image:
    """Rounded to the nearest integer in 0 ... 255."""
    return np.minimum(255.0, np.maximum(0.0, np.floor(image + 0.5)))


def bilinear(image: Image, u: NDArray[np.float64], v: NDArray[np.float64]) -> Image:
    """Values at the image coordinates (u, v), constant beyond the outermost centers."""
    rows, cols = image.shape
    x = np.minimum(np.maximum(u - 0.5, 0.0), float(cols - 1))
    y = np.minimum(np.maximum(v - 0.5, 0.0), float(rows - 1))
    c, r = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    c1, r1 = np.minimum(c + 1, cols - 1), np.minimum(r + 1, rows - 1)
    a, b = x - c, y - r
    top = image[r, c] + a * (image[r, c1] - image[r, c])
    low = image[r1, c] + a * (image[r1, c1] - image[r1, c])
    return np.asarray(top + b * (low - top))


def resized(image: Image, width: int, height: int) -> Image:
    """The image sampled at the pixel centers of a smaller one, as bytes."""
    rows, cols = image.shape
    u = (np.arange(width) + 0.5) * (float(cols) / float(width))
    v = (np.arange(height) + 0.5) * (float(rows) / float(height))
    grid_u, grid_v = np.meshgrid(u, v)
    return to_bytes(bilinear(image, grid_u, grid_v))


def pyramid(image: Image, levels: int, scale: float) -> list[Image]:
    """Level 0 is the image; each further level is smaller by the factor `scale`."""
    rows, cols = image.shape
    out, factor = [image], 1.0
    for _ in range(1, levels):
        factor *= scale
        width = math.floor(float(cols) / factor + 0.5)
        height = math.floor(float(rows) / factor + 0.5)
        out.append(resized(out[-1], width, height))
    return out
