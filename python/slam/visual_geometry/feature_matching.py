"""Matching two rendered images and checking every match against the known geometry.

The scene is a corner of a room with posters, a box and, on request, a wall with a
repeated texture. The renderer knows where the second camera sees every surface point, so a
match is correct when it lies within a few pixels of that point (Mikolajczyk & Schmid, PAMI
27(10), 2005, use the same two measures, precision and recall).
C++ mirror: slam/visual_geometry/feature_matching.hpp.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from ..core.image import Image
from ..core.matching import Match
from ..core.render import Facet, corresponding_pixel, mosaic, tiled
from ..core.rng import Rng
from ..core.types import CameraConfig, Pose3
from .orb import OrbFeature

# Largest distance, in pixels, of a correct match from the true position.
TOLERANCE = 3.0


def room_corner(rng: Rng, repeated: bool) -> tuple[Facet, ...]:
    """Two walls, a floor and a box, in camera-like axes: x right, y down, z away. With
    `repeated` the walls carry one small tile over and over."""

    def wall(across: int, down: int) -> Image:
        if repeated:
            return tiled(mosaic(32, 32, 8, rng), across, down)
        return mosaic(32 * across, 32 * down, 20 * across * down, rng)

    back, side = wall(8, 5), wall(8, 5)
    floor = mosaic(128, 128, 40, rng)
    front, flank = mosaic(96, 96, 60, rng), mosaic(96, 96, 60, rng)
    x, y, z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
    away = (0.0, 0.0, -1.0)
    return (
        Facet((-2.0, -1.5, 4.0), x, y, 4.0, 2.5, back),
        Facet((2.0, -1.5, 4.0), away, y, 4.0, 2.5, side),
        Facet((-2.0, 1.0, 4.0), x, away, 4.0, 4.0, floor),
        Facet((-1.1, 0.1, 2.6), x, y, 0.9, 0.9, front),
        Facet((-0.2, 0.1, 2.6), z, y, 0.9, 0.9, flank),
    )


@dataclass(frozen=True)
class Judged:
    correct: tuple[bool, ...]  # for every match
    possible: int  # features of the first image that have a counterpart in the second
    visible: int  # features of the first image whose surface point the second one sees


def judge(
    scene: tuple[Facet, ...],
    camera: CameraConfig,
    first: Pose3,
    second: Pose3,
    a: Sequence[OrbFeature],
    b: Sequence[OrbFeature],
    matches: Sequence[Match],
) -> Judged:
    """Precision is sum(correct) / len(matches), recall is sum(correct) / possible, and the
    repeatability of the detector is possible / visible."""
    limit = TOLERANCE * TOLERANCE
    truth = [corresponding_pixel(scene, camera, first, second, (f.u, f.v)) for f in a]

    def close(at: tuple[float, float], g: OrbFeature) -> bool:
        du, dv = g.u - at[0], g.v - at[1]
        return du * du + dv * dv <= limit

    correct: list[bool] = []
    for m in matches:
        at = truth[m.query]
        correct.append(at is not None and close(at, b[m.train]))
    seen = [at for at in truth if at is not None]
    possible = sum(1 for at in seen if any(close(at, g) for g in b))
    return Judged(tuple(correct), possible, len(seen))
