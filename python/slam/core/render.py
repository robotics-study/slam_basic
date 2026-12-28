"""Grayscale images of textured rectangles, seen through the pinhole model (spec/
data_formats.md, "렌더링한 영상").

A scene is a list of facets, flat rectangles that carry a texture. Rendering casts four
rays per pixel and averages the texture values where they hit. The geometry is known, so
the pixel at which a second camera sees the same surface point is known too. Textures come
from core/rng. No sine, logarithm or exponential is evaluated per pixel, so the bytes are
the same in every language. C++ mirror: core/render.hpp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from .camera import back_project, project
from .image import Image, bilinear, to_bytes
from .rng import Rng
from .se3 import act_inverse, rotate
from .types import CameraConfig, Pose3, Vec3

BACKGROUND = 128.0
# Offsets of the four rays inside a pixel, along each axis.
_SUBPIXEL = (0.25, 0.75)
# A point counts as visible when nothing lies closer to the camera by this fraction.
_OCCLUSION = 1e-6


@dataclass(frozen=True)
class Facet:
    """The rectangle corner + a right + b down with 0 <= a < width and 0 <= b < height, in
    meters. `right` and `down` are orthogonal unit vectors. The texture covers it."""

    corner: Vec3
    right: Vec3
    down: Vec3
    width: float
    height: float
    texture: Image


@dataclass(frozen=True)
class Light:
    """What the sensor adds to the texture value x: gain * x + offset + noise."""

    gain: float = 1.0
    offset: float = 0.0
    sigma: float = 0.0


def mosaic(width: int, height: int, shapes: int, rng: Rng) -> Image:
    """Gray rectangles and ellipses on top of each other. Seven draws per shape: center,
    size, value and kind."""
    out = np.full((height, width), BACKGROUND)
    rows, cols = np.mgrid[0:height, 0:width]
    largest = max(4, min(width, height) // 3)
    for _ in range(shapes):
        col, row = rng.below(width), rng.below(height)
        half_w, half_h = 2 + rng.below(largest - 2), 2 + rng.below(largest - 2)
        value = float(16 * rng.below(16) + rng.below(16))
        x, y = np.abs(cols - col), np.abs(rows - row)
        if rng.below(3) == 0:
            inside = x * x * half_h * half_h + y * y * half_w * half_w <= (half_w * half_h) ** 2
        else:
            inside = (x <= half_w) & (y <= half_h)
        out[inside] = value
    return out


def tiled(tile: Image, across: int, down: int) -> Image:
    """The same tile again and again: a texture on which places cannot be told apart."""
    return np.tile(tile, (down, across))


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


Floats = NDArray[np.float64]


def _hit(
    facet: Facet, eye: Vec3, d: tuple[Floats, Floats, Floats]
) -> tuple[Floats, Floats, Floats]:
    """Depth t and position (a, b) on the facet of the rays eye + t d; t = inf for a miss."""
    n = _cross(facet.right, facet.down)
    o = (facet.corner[0] - eye[0], facet.corner[1] - eye[1], facet.corner[2] - eye[2])
    with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
        t = (n[0] * o[0] + n[1] * o[1] + n[2] * o[2]) / (n[0] * d[0] + n[1] * d[1] + n[2] * d[2])
        x, y, z = t * d[0] - o[0], t * d[1] - o[1], t * d[2] - o[2]
        a = x * facet.right[0] + y * facet.right[1] + z * facet.right[2]
        b = x * facet.down[0] + y * facet.down[1] + z * facet.down[2]
        inside = (t > 0.0) & (a >= 0.0) & (a < facet.width) & (b >= 0.0) & (b < facet.height)
    return np.where(inside, t, np.inf), a, b


def _rays(camera: CameraConfig, pose: Pose3, u: Floats, v: Floats) -> tuple[Floats, Floats, Floats]:
    """World directions whose camera z is 1, so that the ray parameter is the depth."""
    x, y = (u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy
    r = pose.r
    return (
        r[0] * x + r[1] * y + r[2],
        r[3] * x + r[4] * y + r[5],
        r[6] * x + r[7] * y + r[8],
    )


def render(
    scene: tuple[Facet, ...], camera: CameraConfig, pose: Pose3, light: Light, rng: Rng
) -> Image:
    """The image from T_world_camera = pose, as bytes. One draw per pixel, row by row, when
    light.sigma > 0. The noise is a sum of four uniform numbers with variance sigma^2."""
    total = np.zeros((camera.height, camera.width))
    cols, rows = np.meshgrid(
        np.arange(camera.width, dtype=np.float64), np.arange(camera.height, dtype=np.float64)
    )
    for dv in _SUBPIXEL:
        for du in _SUBPIXEL:
            d = _rays(camera, pose, cols + du, rows + dv)
            depth = np.full(total.shape, np.inf)
            value = np.full(total.shape, BACKGROUND)
            for facet in scene:
                t, a, b = _hit(facet, pose.t, d)
                near = t < depth
                h, w = facet.texture.shape
                depth[near] = t[near]
                value[near] = bilinear(
                    facet.texture,
                    a[near] * (float(w) / facet.width),
                    b[near] * (float(h) / facet.height),
                )
            total = total + value
    out = light.gain * (total / 4.0) + light.offset
    if light.sigma > 0.0:
        z = rng.words(camera.width * camera.height).reshape(total.shape)
        parts = sum((z >> np.uint64(16 * k)) & np.uint64(0xFFFF) for k in range(4))
        unit = (np.asarray(parts, dtype=np.float64) - 131070.0) / 65536.0 * math.sqrt(3.0)
        out = out + light.sigma * unit
    return to_bytes(out)


def _first_depth(scene: tuple[Facet, ...], eye: Vec3, direction: Vec3) -> float:
    d = (np.array([direction[0]]), np.array([direction[1]]), np.array([direction[2]]))
    depth = math.inf
    for facet in scene:
        depth = min(depth, float(_hit(facet, eye, d)[0][0]))
    return depth


def surface_point(
    scene: tuple[Facet, ...], camera: CameraConfig, pose: Pose3, pixel: tuple[float, float]
) -> Vec3 | None:
    """World coordinates of the surface that the pixel shows; None for the background."""
    d = rotate(pose.r, back_project(camera, *pixel))
    depth = _first_depth(scene, pose.t, d)
    if depth == math.inf:
        return None
    return (pose.t[0] + depth * d[0], pose.t[1] + depth * d[1], pose.t[2] + depth * d[2])


def corresponding_pixel(
    scene: tuple[Facet, ...],
    camera: CameraConfig,
    first: Pose3,
    second: Pose3,
    pixel: tuple[float, float],
) -> tuple[float, float] | None:
    """Where the second camera sees the surface point behind a pixel of the first. None for
    the background, and for a point that is hidden or outside the second image."""
    point = surface_point(scene, camera, first, pixel)
    if point is None:
        return None
    p = act_inverse(second, point)
    if p[2] <= 0.0:
        return None
    u, v = project(camera, p)
    if not (0.0 <= u < camera.width and 0.0 <= v < camera.height):
        return None
    direction = (point[0] - second.t[0], point[1] - second.t[1], point[2] - second.t[2])
    # The ray parameter of the point itself is 1.
    hidden = _first_depth(scene, second.t, direction) < 1.0 - _OCCLUSION
    return None if hidden else (u, v)
