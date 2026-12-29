"""Keyframes and map points of a feature-based visual system, and the steps that build them.

A keyframe is a frame whose features are kept. A map point is a position with one binary
descriptor and the list of the keyframes that see it. The steps are matching by descriptor,
the camera pose from matched points (P3P inside RANSAC), new points from a stereo pair or
from two keyframes, and bundle adjustment of some keyframes while the others stay fixed.
Poses are T_world_camera. C++ mirror: slam/visual_slam/feature_map.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

from ..core.camera import back_project
from ..core.factors import pose3_variable, to_pose3
from ..core.least_squares import Options, optimize
from ..core.matching import match, nearest
from ..core.params import ParamSet
from ..core.reprojection import point3_variable, predict_pixel, reprojection_residual
from ..core.rng import Rng
from ..core.se3 import act, act_inverse, compose, interpolate, inverse
from ..core.types import CameraConfig, Descriptor, Feature, Point, Pose3, Vec3
from ..visual_geometry.bundle_adjustment import (
    Bundle,
    Observation,
    bundle_adjust,
    huber_weights,
)
from ..visual_geometry.epipolar_geometry import estimate_relative_pose
from ..visual_geometry.perspective_n_point import estimate_pose
from ..visual_geometry.triangulation import parallax, triangulate

# A point in front of the camera by less than this cannot be projected reliably (m).
_NEAR = 0.05
# Rounds of refinement and new choice of the inliers. The set is usually stable after two.
_MAX_ROUNDS = 4


@dataclass(frozen=True)
class Settings:
    camera: CameraConfig
    stereo: bool  # False: the column in the right image is not read
    max_hamming: int
    match_ratio: float
    threshold: float  # largest reprojection error of an inlier (px)
    confidence: float
    max_trials: int
    min_inliers: int
    min_parallax: float  # between the two rays of a new point (rad)
    start_parallax: float  # median over the points of the first two keyframes (rad)
    min_disparity: float  # of a new point from one stereo pair (px)
    huber: float  # width of the Huber loss (px)
    max_iterations: int

    @staticmethod
    def of(params: ParamSet) -> Settings:
        """From the parameters that all visual estimators declare under the same names."""
        camera = CameraConfig(
            width=params.get_int("width"), height=params.get_int("height"),
            fx=params.get_float("fx"), fy=params.get_float("fy"),
            cx=params.get_float("cx"), cy=params.get_float("cy"),
            depth_min=0.0, depth_max=math.inf,
            sigma_pixel=params.get_float("sigma_pixel"), baseline=params.get_float("baseline"),
        )  # fmt: skip
        return Settings(
            camera=camera,
            stereo=params.get_string("camera_mode") == "stereo",
            max_hamming=params.get_int("max_hamming"),
            match_ratio=params.get_float("match_ratio"),
            threshold=params.get_float("reprojection_threshold"),
            confidence=params.get_float("confidence"),
            max_trials=params.get_int("max_trials"),
            min_inliers=params.get_int("min_inliers"),
            min_parallax=math.radians(params.get_float("min_parallax_deg")),
            start_parallax=math.radians(params.get_float("start_parallax_deg")),
            min_disparity=params.get_float("min_disparity"),
            huber=params.get_float("huber"),
            max_iterations=params.get_int("max_iterations"),
        )


@dataclass
class MapPoint:
    position: Vec3
    descriptor: Descriptor
    seen: dict[int, int] = field(default_factory=dict)  # keyframe -> index of its feature


@dataclass
class Keyframe:
    step: int
    pose: Pose3
    features: tuple[Feature, ...]
    points: list[int]  # map point of every feature, -1 for none


@dataclass(frozen=True)
class Located:
    """The pose of a frame and its confirmed matches (index of the feature, map point)."""

    pose: Pose3
    matches: tuple[tuple[int, int], ...]


def described(feature: Feature) -> Descriptor:
    if feature.descriptor is None:
        raise ValueError("a visual estimator needs features with descriptors")
    return feature.descriptor


def _distance(a: Vec3, b: Vec3) -> float:
    # math.dist rounds differently from the plain formula of the C++ version.
    x, y, z = a[0] - b[0], a[1] - b[1], a[2] - b[2]
    return math.sqrt(x * x + y * y + z * z)


def _with_length_of(before: Bundle, after: Bundle, fixed: int, reference: int) -> Bundle:
    """`after`, scaled about the center of camera `fixed` so that camera `reference` is as far
    from it as in `before`. The reprojection errors do not change."""
    c = after.poses[fixed].t
    scale = _distance(before.poses[reference].t, c) / _distance(after.poses[reference].t, c)

    def scaled(v: Vec3) -> Vec3:
        return (
            c[0] + scale * (v[0] - c[0]),
            c[1] + scale * (v[1] - c[1]),
            c[2] + scale * (v[2] - c[2]),
        )

    return Bundle(
        [Pose3(pose.r, scaled(pose.t)) for pose in after.poses], [scaled(p) for p in after.points]
    )


class FeatureMap:
    def __init__(self, settings: Settings) -> None:
        self.settings = settings
        self.keyframes: list[Keyframe] = []
        self.points: dict[int, MapPoint] = {}  # by id, in order of creation
        self._next = 0
        # Last keyframe of a map started from one camera, -1 while there is none. Its distance
        # to keyframe 0 is the length that was chosen for the map.
        self._reference = -1
        # Features (keyframe, index) that contradict the point they resemble.
        self._rejected: set[tuple[int, int]] = set()

    # --- measurements ---

    def pixel(self, feature: Feature) -> tuple[float, ...]:
        """(u, v), or (u, v, u_right) when the stereo camera saw the point twice."""
        if self.settings.stereo and feature.u_right is not None:
            return (feature.u, feature.v, feature.u_right)
        return (feature.u, feature.v)

    def error(self, pose: Pose3, position: Vec3, feature: Feature) -> float:
        """Length of the reprojection error (px), infinite behind the camera."""
        p = act_inverse(pose, position)
        if not p[2] > _NEAR:
            return math.inf
        measured = self.pixel(feature)
        total = 0.0
        predicted = predict_pixel(self.settings.camera, p, len(measured) == 3)
        for z, h in zip(measured, predicted, strict=True):
            total += (z - h) * (z - h)
        return math.sqrt(total)

    def _ray(self, feature: Feature) -> Point:
        x, y, _ = back_project(self.settings.camera, feature.u, feature.v)
        return (x, y)

    # --- a new frame against the map ---

    def points_of(self, keyframes: Sequence[int]) -> list[int]:
        """The map points that some of the keyframes see, ascending."""
        return sorted({p for k in keyframes for p in self.keyframes[k].points if p >= 0})

    def match_points(
        self, features: Sequence[Feature], ids: Sequence[int]
    ) -> list[tuple[int, int]]:
        found = match(
            [described(f) for f in features], [self.points[i].descriptor for i in ids],
            self.settings.max_hamming, self.settings.match_ratio,
        )  # fmt: skip
        return [(m.query, ids[m.train]) for m in found]

    def confirmed(
        self, pose: Pose3, features: Sequence[Feature], matches: Sequence[tuple[int, int]]
    ) -> tuple[tuple[int, int], ...]:
        return tuple(
            (f, p) for f, p in matches
            if self.error(pose, self.points[p].position, features[f]) <= self.settings.threshold
        )  # fmt: skip

    def locate(
        self, features: Sequence[Feature], ids: Sequence[int], rng: Rng
    ) -> Located | None:
        """The camera pose from the points `ids` without a prediction."""
        return self.locate_from(features, self.match_points(features, ids), rng)

    def locate_from(
        self, features: Sequence[Feature], matches: Sequence[tuple[int, int]], rng: Rng
    ) -> Located | None:
        """The camera pose from matches that may be wrong. None when fewer than min_inliers
        of them agree."""
        s = self.settings
        found = estimate_pose(
            s.camera, [self.points[p].position for _, p in matches],
            [(features[f].u, features[f].v) for f, _ in matches],
            s.threshold, rng, s.confidence, s.max_trials,
        )  # fmt: skip
        return None if found is None else self.refine(found.refined, features, matches)

    def refine(
        self, start: Pose3, features: Sequence[Feature], matches: Sequence[tuple[int, int]]
    ) -> Located | None:
        """The pose with the smallest robust reprojection error of the matches that fit it,
        while the points stay fixed. The set of these matches is determined again after
        every solution. None when it is too small."""
        s = self.settings
        pose, kept = start, self.confirmed(start, features, matches)
        for _ in range(_MAX_ROUNDS):
            if len(kept) < s.min_inliers:
                return None
            variables = [pose3_variable(pose)] + [
                point3_variable(self.points[p].position, fixed=True) for _, p in kept
            ]
            residuals = [
                reprojection_residual(0, n + 1, s.camera, [*self.pixel(features[f])])
                for n, (f, _) in enumerate(kept)
            ]
            options = Options(max_iterations=s.max_iterations, step_tolerance=1e-6)
            found = optimize(variables, residuals, options, huber_weights(s.huber))
            pose = to_pose3(found.state[0])
            again = self.confirmed(pose, features, matches)
            if again == kept:
                break
            kept = again
        return Located(pose, kept) if len(kept) >= s.min_inliers else None

    # --- growth ---

    def add_keyframe(
        self, step: int, pose: Pose3, features: tuple[Feature, ...],
        matches: Sequence[tuple[int, int]],
    ) -> int:  # fmt: skip
        k = len(self.keyframes)
        self.keyframes.append(Keyframe(step, pose, features, [-1] * len(features)))
        for f, p in matches:
            self.observe(k, f, p)
        return k

    def observe(self, k: int, f: int, p: int) -> None:
        self.keyframes[k].points[f] = p
        self.points[p].seen[k] = f

    def _create(self, position: Vec3, descriptor: Descriptor) -> int:
        p = self._next
        self._next += 1
        self.points[p] = MapPoint(position, descriptor)
        return p

    def associate(self, k: int, ids: Sequence[int]) -> None:
        """Looks at the features of keyframe k without a point that resemble one of the
        points `ids`. The pair is added when it fits. When it does not, a point seen only
        once is dropped, and otherwise the feature is taken for wrong and left out of the
        creation of points. Two points with the same descriptor would fail the ratio test
        in every later frame."""
        frame = self.keyframes[k]
        free = [f for f, p in enumerate(frame.points) if p < 0]
        found = nearest(
            [described(frame.features[f]) for f in free], [self.points[i].descriptor for i in ids]
        )
        for m in found:
            f, p = free[m.query], ids[m.train]
            if m.distance > self.settings.max_hamming or p not in self.points:
                continue
            point = self.points[p]
            if k in point.seen:
                self._rejected.add((k, f))
            elif self.error(frame.pose, point.position, frame.features[f]) <= (
                self.settings.threshold
            ):
                self.observe(k, f, p)
            elif len(point.seen) == 1:
                self.remove(p)
            else:
                self._rejected.add((k, f))

    def _free(self, k: int) -> list[int]:
        """Features of keyframe k from which a new point may be made."""
        return [
            f for f, p in enumerate(self.keyframes[k].points)
            if p < 0 and (k, f) not in self._rejected
        ]  # fmt: skip

    def add_stereo_points(self, k: int) -> int:
        """A point for every feature that has none yet, from its disparity. Returns how
        many."""
        frame, camera = self.keyframes[k], self.settings.camera
        assert camera.baseline is not None
        created = 0
        for f in self._free(k):
            feature = frame.features[f]
            if feature.u_right is None:
                continue
            d = feature.u - feature.u_right
            if d < self.settings.min_disparity:
                continue
            z = camera.fx * camera.baseline / d
            x, y = self._ray(feature)
            position = act(frame.pose, (x * z, y * z, z))
            self.observe(k, f, self._create(position, described(feature)))
            created += 1
        return created

    def triangulate_pair(self, a: int, b: int) -> int:
        """Points for features of the keyframes a and b that match each other and belong to
        no map point yet. Returns how many passed the tests of parallax and error."""
        first, second = self.keyframes[a], self.keyframes[b]
        free_a, free_b = self._free(a), self._free(b)
        found = match(
            [described(second.features[f]) for f in free_b],
            [described(first.features[f]) for f in free_a],
            self.settings.max_hamming, self.settings.match_ratio,
        )  # fmt: skip
        created = 0
        for m in found:
            fa, fb = free_a[m.train], free_b[m.query]
            in_a, in_b = first.features[fa], second.features[fb]
            position = triangulate([first.pose, second.pose], [self._ray(in_a), self._ray(in_b)])
            if (
                position is None
                or parallax(first.pose, second.pose, position) < self.settings.min_parallax
                or self.error(first.pose, position, in_a) > self.settings.threshold
                or self.error(second.pose, position, in_b) > self.settings.threshold
            ):
                continue
            p = self._create(position, described(in_b))
            self.observe(a, fa, p)
            self.observe(b, fb, p)
            created += 1
        return created

    def start_from(
        self, frames: Sequence[tuple[int, tuple[Feature, ...]]], origin: Pose3, length: float,
        rng: Rng,
    ) -> bool:  # fmt: skip
        """A map from several images of one camera, given as (step, features). The relative
        pose of the first and the last one gives points, the frames between them are located
        against these, and bundle adjustment refines all of them. The images leave the
        distance between the first and the last center open, and `length` sets it. False,
        with an empty map, when the parallax is too small."""
        s = self.settings
        first, last = frames[0], frames[-1]
        found = match(
            [described(f) for f in last[1]], [described(f) for f in first[1]],
            s.max_hamming, s.match_ratio,
        )  # fmt: skip
        relative = estimate_relative_pose(
            [self._ray(first[1][m.train]) for m in found],
            [self._ray(last[1][m.query]) for m in found],
            s.threshold / s.camera.fx, rng, s.confidence, s.max_trials,
        )  # fmt: skip
        if relative is None or len(relative.inliers) < s.min_inliers:
            return False
        moved = inverse(relative.refined)
        t = (length * moved.t[0], length * moved.t[1], length * moved.t[2])
        end = compose(origin, Pose3(moved.r, t))
        for n, (step, features) in enumerate(frames):
            between = interpolate(origin, end, float(n) / float(len(frames) - 1))
            self.add_keyframe(step, between, features, [])
        newest = self._reference = len(frames) - 1
        self.triangulate_pair(0, newest)
        angles = sorted(
            parallax(origin, end, point.position) for point in self.points.values()
        )
        if len(angles) < s.min_inliers or angles[len(angles) // 2] < s.start_parallax:
            self.keyframes.clear()
            self.points.clear()
            self._reference = -1
            return False
        ids = list(self.points)
        for k in range(1, newest):
            seen = self.locate(self.keyframes[k].features, ids, rng)
            if seen is not None:
                self.keyframes[k].pose = seen.pose
                for f, p in seen.matches:
                    self.observe(k, f, p)
        self.adjust(range(newest + 1))
        for b in range(1, newest + 1):
            for a in range(b):
                self.triangulate_pair(a, b)
        self.adjust(range(newest + 1))
        return True

    # --- bundle adjustment ---

    def adjust(self, free: Sequence[int]) -> None:
        """Bundle adjustment of the keyframes `free` and of the points they see. Other
        keyframes that see these points keep their poses, and keyframe 0 always does. With
        one camera and a single fixed pose the images do not determine the scale, so the result
        is scaled back to the previous length. Then observations with a large error are
        removed."""
        ids = self.points_of(free)
        moving = {k for k in free if k > 0}
        cameras = sorted(moving | {k for p in ids for k in self.points[p].seen})
        row = {k: i for i, k in enumerate(cameras)}
        observations = [
            Observation(row[k], j, self.pixel(self.keyframes[k].features[self.points[p].seen[k]]))
            for j, p in enumerate(ids) for k in sorted(self.points[p].seen)
        ]  # fmt: skip
        start = Bundle(
            [self.keyframes[k].pose for k in cameras], [self.points[p].position for p in ids]
        )
        found = bundle_adjust(
            self.settings.camera, start, observations,
            fixed_poses=[row[k] for k in cameras if k not in moving],
            huber=self.settings.huber, max_iterations=self.settings.max_iterations,
            step_tolerance=1e-4,
        ).bundle  # fmt: skip
        if len(cameras) - len(moving) == 1 and self._reference in moving:
            fixed = next(row[k] for k in cameras if k not in moving)
            found = _with_length_of(start, found, fixed, row[self._reference])
        for k in cameras:
            self.keyframes[k].pose = found.poses[row[k]]
        for j, p in enumerate(ids):
            self.points[p].position = found.points[j]
        self.remove_outliers(ids)

    def remove_outliers(self, ids: Sequence[int]) -> None:
        for p in ids:
            point = self.points[p]
            for k in sorted(point.seen):
                frame = self.keyframes[k]
                f = point.seen[k]
                if self.error(frame.pose, point.position, frame.features[f]) > (
                    self.settings.threshold
                ):
                    del point.seen[k]
                    frame.points[f] = -1
            if not self._supported(point):
                self.remove(p)

    def _supported(self, point: MapPoint) -> bool:
        """Two views determine a point, and so does one stereo view."""
        if len(point.seen) >= 2:
            return True
        return any(
            len(self.pixel(self.keyframes[k].features[f])) == 3 for k, f in point.seen.items()
        )

    def merge(self, p: int, q: int) -> None:
        """Gives the observations of point p to q and removes p."""
        if p == q or p not in self.points:
            return
        for k, f in self.points[p].seen.items():
            if k in self.points[q].seen:
                self.keyframes[k].points[f] = -1
            else:
                self.observe(k, f, q)
        del self.points[p]

    def merge_similar(self, k: int, ids: Sequence[int]) -> None:
        """Merges the points of keyframe k into those of `ids` that they resemble and whose
        prediction fits the same feature."""
        frame = self.keyframes[k]
        mine = [(f, p) for f, p in enumerate(frame.points) if p >= 0]
        for i, q in self.match_points([frame.features[f] for f, _ in mine], ids):
            f, p = mine[i]
            if self.error(frame.pose, self.points[q].position, frame.features[f]) <= (
                self.settings.threshold
            ):
                self.merge(p, q)

    def remove(self, p: int) -> None:
        for k, f in self.points[p].seen.items():
            self.keyframes[k].points[f] = -1
        del self.points[p]
