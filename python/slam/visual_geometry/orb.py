"""Oriented FAST corners with a rotated BRIEF descriptor (Rublee et al., ORB, ICCV 2011).

Corners are detected on every level of an image pyramid. The direction from a corner to the
intensity centroid of its patch gives an orientation. The descriptor holds 256 comparisons
between two pixels of the smoothed patch (Calonder et al., BRIEF, ECCV 2010), whose
positions are rotated by the orientation. Two simplifications: the pairs are drawn from a
Gaussian as in BRIEF and not selected by learning, and rotations are rounded to 12 degrees.
C++ mirror: slam/visual_geometry/orb.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..core.image import Image, gaussian_window, pyramid, smoothed
from ..core.rng import Rng
from ..core.types import DESCRIPTOR_BITS, Descriptor
from .corner_detection import (
    fast_response,
    harris_response,
    local_maxima,
    strongest,
    structure_tensor,
)

RADIUS = 15  # of the patch, in pixels of its level
BINS = 30  # rotations of the pattern, 12 degrees apart
_MARGIN = RADIUS + 1  # rounding a rotated offset can add a pixel
_PATTERN_SEED = 2011
_PATTERN_SIGMA = 31.0 / 5.0
_SMOOTHING = 2.0
_TENSOR_SIGMA = 1.5
_FIXED = 16384.0

Pair = tuple[int, int, int, int]  # (x, y) of the first and of the second pixel


@dataclass(frozen=True)
class OrbOptions:
    count: int = 300  # at most this many features per image
    levels: int = 4
    scale: float = 1.2  # between two levels
    threshold: float = 15.0  # of the segment test, in gray values
    oriented: bool = True  # False leaves the pattern unrotated, as in BRIEF


@dataclass(frozen=True)
class OrbFeature:
    u: float  # image coordinates on level 0
    v: float
    level: int
    angle: float  # radians, from +u toward +v
    response: float  # Harris response on its level
    descriptor: Descriptor


def brief_pattern() -> list[Pair]:
    """256 pairs of offsets, each coordinate Gaussian and rounded, inside the patch."""
    rng = Rng(_PATTERN_SEED)

    def offset() -> tuple[int, int]:
        while True:
            x = math.floor(rng.gaussian(0.0, _PATTERN_SIGMA) + 0.5)
            y = math.floor(rng.gaussian(0.0, _PATTERN_SIGMA) + 0.5)
            if x * x + y * y <= (RADIUS - 1) * (RADIUS - 1):
                return x, y

    return [(*offset(), *offset()) for _ in range(DESCRIPTOR_BITS)]


def rotated_pattern(pattern: list[Pair], turn: int) -> list[Pair]:
    """The pattern rotated by turn * 12 degrees. Cosine and sine are rounded to integers
    first, so that no language rounds an offset differently."""
    angle = 2.0 * math.pi * float(turn) / float(BINS)
    c = math.floor(_FIXED * math.cos(angle) + 0.5)
    s = math.floor(_FIXED * math.sin(angle) + 0.5)

    def rotate(x: int, y: int) -> tuple[int, int]:
        return (
            math.floor(float(c * x - s * y) / _FIXED + 0.5),
            math.floor(float(s * x + c * y) / _FIXED + 0.5),
        )

    return [(*rotate(x1, y1), *rotate(x2, y2)) for x1, y1, x2, y2 in pattern]


_PATTERNS = [
    np.array(rotated_pattern(brief_pattern(), turn), dtype=np.int64) for turn in range(BINS)
]
_DISC = np.array(
    [
        (y, x)
        for y in range(-RADIUS, RADIUS + 1)
        for x in range(-RADIUS, RADIUS + 1)
        if x * x + y * y <= RADIUS * RADIUS
    ]
)


def orientation(image: Image, row: int, col: int) -> float:
    """Angle of the vector from the pixel to the intensity centroid of the disc around it,
    in (-pi, pi]."""
    values = image[row + _DISC[:, 0], col + _DISC[:, 1]]
    m10 = float((values * _DISC[:, 1]).sum())
    m01 = float((values * _DISC[:, 0]).sum())
    return math.atan2(m01, m10)


def angle_bin(angle: float) -> int:
    """The nearest of the 30 rotations."""
    return math.floor(angle * float(BINS) / (2.0 * math.pi) + 0.5) % BINS


def describe(smooth: Image, row: int, col: int, turn: int) -> Descriptor:
    """Bit k is 1 when the first pixel of pair k is darker than the second."""
    p = _PATTERNS[turn]
    bits = smooth[row + p[:, 1], col + p[:, 0]] < smooth[row + p[:, 3], col + p[:, 2]]
    raw = np.packbits(bits, bitorder="little").tobytes()
    return tuple(int.from_bytes(raw[4 * k : 4 * k + 4], "little") for k in range(len(raw) // 4))


def features_per_level(options: OrbOptions) -> list[int]:
    """The total divided among the levels in proportion to their areas."""
    areas, area = [1.0], 1.0
    for _ in range(1, options.levels):
        area /= options.scale * options.scale
        areas.append(area)
    total = 0.0
    for a in areas:
        total += a
    return [math.floor(float(options.count) * a / total + 0.5) for a in areas]


def extract(image: Image, options: OrbOptions) -> list[OrbFeature]:
    """Features of all levels, each level in the order of descending Harris response."""
    found: list[OrbFeature] = []
    quota = features_per_level(options)
    for level, picture in enumerate(pyramid(image, options.levels, options.scale)):
        rows, cols = picture.shape
        corners = local_maxima(fast_response(picture), options.threshold, _MARGIN)
        harris = harris_response(structure_tensor(picture, _TENSOR_SIGMA))
        smooth = smoothed(picture, gaussian_window(_SMOOTHING))
        to_u = float(image.shape[1]) / float(cols)
        to_v = float(image.shape[0]) / float(rows)
        for row, col in strongest(corners, harris, quota[level]):
            angle = orientation(picture, row, col)
            turn = angle_bin(angle) if options.oriented else 0
            found.append(
                OrbFeature(
                    (float(col) + 0.5) * to_u,
                    (float(row) + 0.5) * to_v,
                    level,
                    angle,
                    float(harris[row, col]),
                    describe(smooth, row, col, turn),
                )
            )
    return found
