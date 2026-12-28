"""Loop closure candidates from images, the page "Appearance-Based Place Recognition".

Every new image is scored against the earlier ones by its bag of words. Two checks follow
(Gálvez-López & Tardós, T-RO 28(5), 2012). Consecutive images must find the same place, and
the matched features must agree with one relative pose of the camera.

The images are simulated. A robot drives along a square corridor whose walls carry objects,
and an object is a group of points with binary descriptors. A share of the objects repeats
in many places. Descriptors are random bit strings around a limited number of prototypes and
bits flip at every observation. Pixels, visibility and occlusion come from the camera model.
C++ mirror: slam/place_recognition/appearance_based.hpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.bag_of_words import BowVector, InvertedIndex, similarity
from ..core.camera import CameraSimulator, back_project, camera_pose, flip_bits
from ..core.matching import match
from ..core.points import draw_descriptor
from ..core.rng import Rng
from ..core.se3 import lift
from ..core.types import (
    Box3,
    CameraConfig,
    Descriptor,
    Feature,
    Point,
    Pose,
    Vec3,
    WorldConfig,
)
from ..core.world import World
from ..visual_geometry.epipolar_geometry import estimate_relative_pose

# --- the simulated building ---

OUTER, INNER = 8.0, 5.0  # half widths of the square corridor, in meters
CENTER_LINE = 0.5 * (OUTER + INNER)
_SPACING = 1.0  # between neighboring objects on a wall
_GAP = 0.01  # between a point and its wall
_POINTS_PER_OBJECT = 8
_VARIATION = 0.08  # share of bits in which a point differs from its prototype
_LOOK_AHEAD = 1.5  # the robot faces the point of its path this far ahead, in meters

CAMERA = CameraConfig(
    width=320,
    height=240,
    fx=200.0,
    fy=200.0,
    cx=160.0,
    cy=120.0,
    depth_min=0.5,
    depth_max=7.0,
    sigma_pixel=0.5,
    mount=(0.2, 0.0, 1.1, 0.0, 0.0, 0.0),
    p_detect=0.8,
    false_rate=8.0,
    ids_given=False,
    descriptor_flip=0.05,
)


@dataclass(frozen=True)
class WallObject:
    """Points on a wall: offset along it, height, and descriptor."""

    offsets: tuple[tuple[float, float], ...]
    descriptors: tuple[Descriptor, ...]


@dataclass(frozen=True)
class Style:
    """What all buildings have in common: the prototypes and the repeated objects."""

    prototypes: tuple[Descriptor, ...]
    common: tuple[WallObject, ...]


def draw_object(prototypes: Sequence[Descriptor], rng: Rng) -> WallObject:
    offsets: list[tuple[float, float]] = []
    descriptors: list[Descriptor] = []
    for _ in range(_POINTS_PER_OBJECT):
        along = 0.8 * rng.uniform01() - 0.4
        offsets.append((along, 0.2 + 2.0 * rng.uniform01()))
        kind = prototypes[rng.below(len(prototypes))]
        descriptors.append(flip_bits(rng, kind, _VARIATION))
    return WallObject(tuple(offsets), tuple(descriptors))


def draw_style(n_prototypes: int, n_common: int, rng: Rng) -> Style:
    prototypes = tuple(draw_descriptor(rng) for _ in range(n_prototypes))
    return Style(prototypes, tuple(draw_object(prototypes, rng) for _ in range(n_common)))


@dataclass(frozen=True)
class Building:
    points: tuple[Vec3, ...]
    descriptors: tuple[Descriptor, ...]


def build(style: Style, repeated: float, twin: bool, rng: Rng) -> Building:
    """Objects along both walls of the four sides. Each one is drawn from the common objects
    with probability `repeated` and is unique otherwise. With `twin` the third side carries
    the objects of the first, so that two places look exactly alike."""
    sides: list[list[tuple[float, float, WallObject]]] = []
    for side in range(4):
        if twin and side == 2:
            sides.append(sides[0])
            continue
        objects: list[tuple[float, float, WallObject]] = []
        for reach, wall in ((OUTER, OUTER - _GAP), (INNER, INNER + _GAP)):
            for k in range(int(2.0 * reach / _SPACING)):
                along = -reach + (float(k) + 0.5) * _SPACING
                if rng.uniform01() < repeated:
                    chosen = style.common[rng.below(len(style.common))]
                else:
                    chosen = draw_object(style.prototypes, rng)
                objects.append((along, wall, chosen))
        sides.append(objects)
    points: list[Vec3] = []
    descriptors: list[Descriptor] = []
    for (dx, dy), objects in zip(_DIRECTIONS, sides, strict=True):
        for along, wall, chosen in objects:
            for (offset, z), d in zip(chosen.offsets, chosen.descriptors, strict=True):
                s = along + offset
                points.append((dx * s + dy * wall, dy * s - dx * wall, z))
                descriptors.append(d)
    return Building(tuple(points), tuple(descriptors))


# Directions of travel, counterclockwise. The outer wall is on the right, at (dy, -dx).
_DIRECTIONS = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))


def ring_point(s: float, shift: float) -> Point:
    """Position after the distance s along the center line, moved `shift` to the right."""
    side = 2.0 * CENTER_LINE
    turns = math.floor(s / side)
    dx, dy = _DIRECTIONS[turns % 4]
    a = s - float(turns) * side - CENTER_LINE
    wall = CENTER_LINE + shift
    return (dx * a + dy * wall, dy * a - dx * wall)


def ring_pose(s: float, shift: float) -> Pose:
    x, y = ring_point(s, shift)
    ax, ay = ring_point(s + _LOOK_AHEAD, shift)
    return Pose(x, y, math.atan2(ay - y, ax - x))


@dataclass(frozen=True)
class View:
    pose: Pose
    features: tuple[Feature, ...]

    @property
    def descriptors(self) -> list[Descriptor]:
        return [f.descriptor for f in self.features if f.descriptor is not None]


def drive(
    building: Building, camera: CameraConfig, count: int, step: float, shift: float, seed: int
) -> list[View]:
    """`count` images, `step` meters apart. From the second lap on the robot keeps `shift`
    meters to the right of its first path."""
    block = Box3((-INNER, -INNER, 0.0), (INNER, INNER, 3.0))
    world = World(WorldConfig(boxes=(block,)))
    simulator = CameraSimulator(camera, building.points, building.descriptors, world.blocked, seed)
    lap = 8.0 * CENTER_LINE
    views: list[View] = []
    for k in range(count):
        s = float(k) * step
        pose = ring_pose(s, shift if s >= lap else 0.0)
        views.append(View(pose, simulator.observe(camera_pose(lift(pose), camera))[0]))
    return views


def same_place(a: Pose, b: Pose, radius: float = 4.0, min_cosine: float = 0.8) -> bool:
    """The ground truth: close to each other and facing about the same way."""
    dx, dy = a.x - b.x, a.y - b.y
    turn = math.cos(a.theta) * math.cos(b.theta) + math.sin(a.theta) * math.sin(b.theta)
    return dx * dx + dy * dy <= radius * radius and turn >= min_cosine


# --- detection ---


def geometric_inliers(
    a: Sequence[Feature],
    b: Sequence[Feature],
    camera: CameraConfig,
    rng: Rng,
    threshold: float = 2.0,
    max_trials: int = 100,
) -> int:
    """Matches of the two images that agree with one essential matrix, found by RANSAC.
    `threshold` is a distance in pixels. 0 when no relative pose was found."""
    left = [f for f in a if f.descriptor is not None]
    right = [f for f in b if f.descriptor is not None]
    pairs = match(
        [f.descriptor for f in left if f.descriptor], [f.descriptor for f in right if f.descriptor]
    )
    p: list[Point] = []
    q: list[Point] = []
    for m in pairs:
        x, y, _ = back_project(camera, left[m.query].u, left[m.query].v)
        p.append((x, y))
        x, y, _ = back_project(camera, right[m.train].u, right[m.train].v)
        q.append((x, y))
    found = estimate_relative_pose(p, q, threshold / camera.fx, rng, 0.99, max_trials)
    return 0 if found is None else len(found.inliers)


@dataclass(frozen=True)
class Candidate:
    image: int  # the best earlier image, -1 for none
    score: float  # similarity of the bags of words
    normalized: float  # divided by the similarity to the previous image
    streak: int  # see `streaks`


def streaks(images: Sequence[int], near: int = 3) -> list[int]:
    """For every query the number of consecutive queries, up to this one, whose best images
    differ by at most `near` from one to the next. 0 for a query without an image (-1)."""
    out: list[int] = []
    for t, image in enumerate(images):
        if image < 0:
            out.append(0)
            continue
        steady = t > 0 and images[t - 1] >= 0 and abs(image - images[t - 1]) <= near
        out.append(out[-1] + 1 if steady else 1)
    return out


def candidates(
    vectors: Sequence[BowVector], size: int, exclude: int = 15, near: int = 3
) -> list[Candidate]:
    """For every image the most similar one among those at least `exclude` >= 1 images older.
    The first image wins a tie."""
    index = InvertedIndex(size)
    best: list[tuple[int, float, float]] = []
    for t, vector in enumerate(vectors):
        if t >= exclude:
            index.add(vectors[t - exclude])
        scores = index.scores(vector)
        score = max(scores, default=0.0)
        if score <= 0.0:
            best.append((-1, 0.0, 0.0))
            continue
        # A blurred or empty previous image would make every candidate look good.
        reference = max(similarity(vector, vectors[t - 1]), 0.05)
        best.append((scores.index(score), score, score / reference))
    lengths = streaks([image for image, _, _ in best], near)
    return [Candidate(*b, streak) for b, streak in zip(best, lengths, strict=True)]


# --- evaluation ---


@dataclass(frozen=True)
class Operating:
    threshold: float
    precision: float
    recall: float


def precision_recall(
    scores: Sequence[float], correct: Sequence[bool], positives: int
) -> list[Operating]:
    """One point for every different score used as the threshold, from the highest to the
    lowest. `scores` and `correct` belong to the reported loop closures; `positives` is the
    number of images for which a loop closure exists."""
    order = sorted(range(len(scores)), key=lambda i: -scores[i])
    out: list[Operating] = []
    right = 0
    for k, i in enumerate(order):
        right += 1 if correct[i] else 0
        if k + 1 < len(order) and scores[order[k + 1]] == scores[i]:
            continue
        recall = float(right) / float(positives) if positives else 0.0
        out.append(Operating(scores[i], float(right) / float(k + 1), recall))
    return out


def recall_at_full_precision(curve: Sequence[Operating]) -> float:
    """The largest recall without a single false loop closure."""
    return max((p.recall for p in curve if p.precision == 1.0), default=0.0)
