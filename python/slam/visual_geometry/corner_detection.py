"""Detectors of image points that can be found again, the page "Feature Detection,
Description and Matching".

The structure tensor sums the products of the image gradient over a window. Its two
eigenvalues tell flat regions, edges and corners apart (Harris & Stephens, Alvey 1988; Shi
& Tomasi, CVPR 1994). FAST compares a pixel with a circle of 16 pixels (Rosten & Drummond,
ECCV 2006). The Laplacian of the smoothed image, multiplied by the variance of the
smoothing, selects a scale (Lindeberg, IJCV 30(2), 1998).
C++ mirror: slam/visual_geometry/corner_detection.hpp.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.image import Image, gaussian_window, smoothed

# The circle of radius 3 around a pixel, clockwise from the top: (row, col) offsets.
CIRCLE: tuple[tuple[int, int], ...] = (
    (-3, 0), (-3, 1), (-2, 2), (-1, 3), (0, 3), (1, 3), (2, 2), (3, 1),
    (3, 0), (3, -1), (2, -2), (1, -3), (0, -3), (-1, -3), (-2, -2), (-3, -1),
)  # fmt: skip


@dataclass(frozen=True)
class StructureTensor:
    """The entries of [[xx, xy], [xy, yy]] at every pixel."""

    xx: Image
    xy: Image
    yy: Image


def gradients(image: Image) -> tuple[Image, Image]:
    """Central differences along the columns (x) and the rows (y); 0 on the border."""
    gx, gy = np.zeros(image.shape), np.zeros(image.shape)
    gx[:, 1:-1] = 0.5 * (image[:, 2:] - image[:, :-2])
    gy[1:-1, :] = 0.5 * (image[2:, :] - image[:-2, :])
    return gx, gy


def structure_tensor(image: Image, sigma: float) -> StructureTensor:
    """Weighted mean of g g^T over a Gaussian window with standard deviation sigma."""
    gx, gy = gradients(image)
    window = gaussian_window(sigma)
    return StructureTensor(
        smoothed(gx * gx, window), smoothed(gx * gy, window), smoothed(gy * gy, window)
    )


def eigenvalues(tensor: StructureTensor) -> tuple[Image, Image]:
    """The smaller and the larger eigenvalue at every pixel."""
    mean = 0.5 * (tensor.xx + tensor.yy)
    half = 0.5 * (tensor.xx - tensor.yy)
    root = np.sqrt(half * half + tensor.xy * tensor.xy)
    return mean - root, mean + root


def harris_response(tensor: StructureTensor, k: float = 0.04) -> Image:
    """det - k trace^2: positive at corners, negative on edges, near 0 in flat regions."""
    trace = tensor.xx + tensor.yy
    return tensor.xx * tensor.yy - tensor.xy * tensor.xy - k * (trace * trace)


def fast_response(image: Image, arc: int = 9) -> Image:
    """The largest t such that `arc` contiguous pixels of the circle are all brighter than
    the center by at least t, or all darker by at least t. A pixel passes the segment test
    with the threshold t0 when its response exceeds t0. 0 within 3 pixels of the border."""
    rows, cols = image.shape
    out = np.zeros(image.shape)
    if rows < 7 or cols < 7:
        return out
    center = image[3:-3, 3:-3]
    diff = np.stack([image[3 + r : rows - 3 + r, 3 + c : cols - 3 + c] - center for r, c in CIRCLE])
    best = np.zeros(center.shape)
    for start in range(16):
        run = diff[[(start + k) % 16 for k in range(arc)]]
        best = np.maximum(best, np.maximum(run.min(axis=0), (-run).min(axis=0)))
    out[3:-3, 3:-3] = best
    return out


def local_maxima(response: Image, threshold: float, margin: int = 1) -> list[tuple[int, int]]:
    """Pixels (row, col) above the threshold that no 8-neighbor exceeds, row by row. Among
    equal neighbors the first one is kept. `margin` >= 1 border pixels are left out."""
    rows, cols = response.shape
    if rows <= 2 * margin or cols <= 2 * margin:
        return []
    r0, r1, c0, c1 = margin, rows - margin, margin, cols - margin
    x = response[r0:r1, c0:c1]
    keep = x > threshold
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            if (dr, dc) == (0, 0):
                continue
            other = response[r0 + dr : r1 + dr, c0 + dc : c1 + dc]
            keep &= x > other if (dr, dc) < (0, 0) else x >= other
    return [(int(r) + r0, int(c) + c0) for r, c in np.argwhere(keep)]


def strongest(points: list[tuple[int, int]], response: Image, count: int) -> list[tuple[int, int]]:
    """The `count` points with the largest response, in descending order; the earlier point
    first on a tie."""
    return sorted(points, key=lambda p: -float(response[p]))[:count]


def scale_response(image: Image, row: int, col: int, sigmas: list[float]) -> list[float]:
    """sigma^2 times the Laplacian of the image smoothed with sigma, at one pixel that is
    not on the border. Its extremum over sigma is the scale of the structure there."""
    out: list[float] = []
    for sigma in sigmas:
        s = smoothed(image, gaussian_window(sigma))
        around = (s[row, col - 1] + s[row, col + 1]) + (s[row - 1, col] + s[row + 1, col])
        out.append(sigma * sigma * float(around - 4.0 * s[row, col]))
    return out
