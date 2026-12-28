"""Pinhole camera observing the 3D points of a scenario (spec/data_formats.md, "camera 모델").

`project` is the measurement model algorithms share. `CameraSimulator` adds what a real
front end adds to it: a limited view, occlusion, pixel noise, missed points, wrong
matches, features that belong to no point, and bit errors in binary descriptors. All of
its draws come from one substream, so a camera never changes the other inputs of a run.
"""

from __future__ import annotations

import math
from collections.abc import Callable

from .least_squares import Matrix, Vector
from .points import draw_descriptor
from .rng import Rng, Stream, substream
from .se3 import act, act_inverse, compose, from_degrees
from .types import (
    DESCRIPTOR_BITS,
    CameraConfig,
    Descriptor,
    Feature,
    Pose3,
    Vec3,
)

# Camera axes (x right, y down, z forward) in body axes (x forward, y left, z up).
OPTICAL = Pose3((0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0), (0.0, 0.0, 0.0))

# blocked(eye, point): is the point hidden from the eye by the environment?
Blocked = Callable[[Vec3, Vec3], bool]


def camera_pose(body: Pose3, camera: CameraConfig) -> Pose3:
    """T_world_camera of a camera mounted on the body."""
    return compose(compose(body, from_degrees(camera.mount)), OPTICAL)


def project(camera: CameraConfig, p: Vec3) -> tuple[float, float]:
    """Pixel (u, v) of the point p given in the camera frame; p[2] must be positive."""
    return (
        camera.fx * p[0] / p[2] + camera.cx,
        camera.fy * p[1] / p[2] + camera.cy,
    )


def back_project(camera: CameraConfig, u: float, v: float) -> Vec3:
    """The point at depth 1 on the ray of the pixel; the inverse of `project` up to depth."""
    return ((u - camera.cx) / camera.fx, (v - camera.cy) / camera.fy, 1.0)


def projection_jacobian(camera: CameraConfig, p: Vec3) -> Matrix:
    """Derivative of the pixel with respect to the point in the camera frame (2x3)."""
    x, y, z = p
    return [
        [camera.fx / z, 0.0, -(camera.fx * x) / (z * z)],
        [0.0, camera.fy / z, -(camera.fy * y) / (z * z)],
    ]


def pose_row(row: Vector, p: Vec3) -> Vector:
    """Chain rule from the point in the camera frame to xi = (rho, phi) for one row of a
    Jacobian: under T_world_camera Exp(xi) the point moves by -rho + p x phi."""
    a, b, c = row
    x, y, z = p
    return [-a, -b, -c, b * z - c * y, c * x - a * z, a * y - b * x]


def pose_jacobian(camera: CameraConfig, p: Vec3) -> Matrix:
    """Derivative of the pixel with respect to xi = (rho, phi) when the camera pose
    becomes T_world_camera Exp(xi) (2x6)."""
    return [pose_row(row, p) for row in projection_jacobian(camera, p)]


def disparity(camera: CameraConfig, depth: float) -> float:
    """u - u_right of a point at this depth in a rectified stereo pair."""
    assert camera.baseline is not None
    return camera.fx * camera.baseline / depth


def flip_bits(rng: Rng, bits: Descriptor, p: float) -> Descriptor:
    """Flip every bit independently with probability p < 1. Draws the gaps between
    flipped bits, which are geometric, instead of one number per bit."""
    if p <= 0.0:
        return bits
    words = list(bits)
    log_keep = math.log(1.0 - p)
    k = -1
    while True:
        k += 1 + math.floor(math.log(1.0 - rng.uniform01()) / log_keep)
        if k >= DESCRIPTOR_BITS:
            return tuple(words)
        words[k >> 5] ^= 1 << (k & 31)


class CameraSimulator:
    """Yields the features of each frame. ``observe`` must be called once per frame in
    order, because every call advances the substream."""

    def __init__(
        self,
        config: CameraConfig,
        points: tuple[Vec3, ...],
        descriptors: tuple[Descriptor, ...] | None,
        blocked: Blocked,
        seed: int,
    ) -> None:
        self._config = config
        self._points = points
        self._descriptors = descriptors
        self._blocked = blocked
        self._rng = substream(seed, Stream.CAMERA)

    def observe(self, pose: Pose3) -> tuple[tuple[Feature, ...], tuple[int, ...]]:
        """(features, true point ids) seen from T_world_camera = pose. The true id is -1
        for a feature that is not the image of its point."""
        right_eye = act(pose, (self._config.baseline or 0.0, 0.0, 0.0))
        found: list[tuple[Feature, int]] = []
        for point_id in range(len(self._points)):
            labeled = self._observe_point(point_id, pose, right_eye)
            if labeled is not None:
                found.append(labeled)
        for _ in range(self._rng.poisson(self._config.false_rate)):
            found.append((self._false_feature(), -1))
        if not self._config.ids_given:
            # Otherwise the order of the list would reveal the ids.
            self._rng.shuffle(found)
        return tuple(f for f, _ in found), tuple(true_id for _, true_id in found)

    def _in_image(self, u: float, v: float) -> bool:
        return 0.0 <= u < self._config.width and 0.0 <= v < self._config.height

    def _random_pixel(self) -> tuple[float, float]:
        u = float(self._config.width) * self._rng.uniform01()
        return u, float(self._config.height) * self._rng.uniform01()

    def _observe_point(
        self, point_id: int, pose: Pose3, right_eye: Vec3
    ) -> tuple[Feature, int] | None:
        camera, rng = self._config, self._rng
        point = self._points[point_id]
        p = act_inverse(pose, point)
        if not camera.depth_min <= p[2] <= camera.depth_max:
            return None
        u, v = project(camera, p)
        if not self._in_image(u, v) or self._blocked(pose.t, point):
            return None
        if not rng.bernoulli(camera.p_detect):
            return None
        outlier = rng.bernoulli(camera.p_outlier)
        if outlier:
            seen_u, seen_v = self._random_pixel()
        else:
            seen_u = u + rng.gaussian(0.0, camera.sigma_pixel)
            seen_v = v + rng.gaussian(0.0, camera.sigma_pixel)
            if not self._in_image(seen_u, seen_v):
                return None
        u_right = None
        if camera.baseline is not None and not outlier:
            u_right = self._observe_right(u - disparity(camera, p[2]), v, right_eye, point)
        descriptor = None
        if self._descriptors is not None and camera.descriptor_flip is not None:
            descriptor = flip_bits(rng, self._descriptors[point_id], camera.descriptor_flip)
        shown_id = point_id if camera.ids_given else None
        feature = Feature(seen_u, seen_v, id=shown_id, u_right=u_right, descriptor=descriptor)
        return feature, -1 if outlier else point_id

    def _observe_right(self, u: float, v: float, eye: Vec3, point: Vec3) -> float | None:
        """Column of the point in the right image, or None when it is not seen there."""
        if not self._in_image(u, v) or self._blocked(eye, point):
            return None
        seen = u + self._rng.gaussian(0.0, self._config.sigma_pixel)
        return seen if self._in_image(seen, v) else None

    def _false_feature(self) -> Feature:
        u, v = self._random_pixel()
        wants_descriptor = self._config.descriptor_flip is not None
        return Feature(u, v, descriptor=draw_descriptor(self._rng) if wants_descriptor else None)
