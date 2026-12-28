"""Data association on a landmark map: which landmark does each detection show?

Three functions decide it for one step, given a predicted pose with its covariance:

- `compatible`: the gate. A pair is individually compatible if the squared Mahalanobis
  distance of its innovation is below the chi-square quantile with 2 degrees of freedom.
- `nearest_neighbor`: every detection takes the compatible landmark of smallest distance.
  The decisions are independent, so two detections may take the same landmark.
- `joint_compatibility`: the branch and bound search of Neira & Tardos (T-RA 2001, JCBB)
  for the largest set of pairs whose innovations are compatible TOGETHER. Ties in size go
  to the smaller joint distance.

`localize` runs the extended Kalman filter over a whole drive with either of them. All of it
builds on core/pose_gaussian. C++ mirror: features/data_association.hpp.
"""

from __future__ import annotations

import enum
import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..core.least_squares import Matrix, Vector, solve_lower
from ..core.pose_gaussian import Innovation, PoseEstimate, correct, innovation, propagate
from ..core.stats import chi2_quantile
from ..core.types import Detection, Point, Twist

UNPAIRED = -1


class Method(enum.Enum):
    NEAREST = "nearest"
    JOINT = "joint"
    GIVEN = "given"


@dataclass(frozen=True)
class Stack:
    """Innovations of several pairs taken together, with their covariance S = H P H^T + R in
    factored form: S = L L^T and w = L^-1 y, so the joint distance y^T S^-1 y is |w|^2.
    Adding a pair appends two rows and leaves the others as they are."""

    h: Matrix
    low: Matrix
    w: Vector
    distance: float


EMPTY = Stack([], [], [], 0.0)


def stacked(stack: Stack, one: Innovation, covariance: Matrix, r: Vector) -> Stack:
    """The stack with one more pair. The distance never decreases."""
    h = list(stack.h)
    low = list(stack.low)
    w = list(stack.w)
    distance = stack.distance
    for i in range(2):
        row = one.h[i]
        ph = [0.0, 0.0, 0.0]
        for a in range(3):
            for b in range(3):
                ph[a] += covariance[a][b] * row[b]
        cross: Vector = []
        for other in h:
            cross.append(other[0] * ph[0] + other[1] * ph[1] + other[2] * ph[2])
        left = solve_lower(low, cross)
        pivot = row[0] * ph[0] + row[1] * ph[1] + row[2] * ph[2] + r[i]
        rest = one.y[i]
        for a in range(len(left)):
            pivot -= left[a] * left[a]
            rest -= left[a] * w[a]
        root = math.sqrt(pivot)  # pivot >= r[i] > 0: the conditional variance of this row
        h.append(row)
        low.append([*left, root])
        w.append(rest / root)
        distance += w[-1] * w[-1]
    return Stack(h, low, w, distance)


@dataclass(frozen=True)
class Candidate:
    """An individually compatible pair of a detection."""

    landmark: int
    innovation: Innovation
    distance: float


def compatible(
    predicted: PoseEstimate, landmarks: Sequence[Point], z: Detection, r: Vector, confidence: float
) -> list[Candidate]:
    """The landmarks inside the gate of one detection, nearest first."""
    gate = chi2_quantile(confidence, 2)
    found: list[Candidate] = []
    for k, landmark in enumerate(landmarks):
        one = innovation(predicted.pose, landmark, z.range, z.bearing)
        distance = stacked(EMPTY, one, predicted.covariance, r).distance
        if distance <= gate:
            found.append(Candidate(k, one, distance))
    found.sort(key=lambda c: (c.distance, c.landmark))
    return found


def nearest_neighbor(options: Sequence[Sequence[Candidate]]) -> list[int]:
    """The nearest compatible landmark of every detection, or UNPAIRED."""
    return [found[0].landmark if found else UNPAIRED for found in options]


@dataclass(frozen=True)
class Search:
    pairs: list[int]  # per detection the index of its landmark, or UNPAIRED
    distance: float  # joint distance of the pairs
    nodes: int  # number of hypotheses the search has looked at


def joint_compatibility(
    options: Sequence[Sequence[Candidate]], covariance: Matrix, r: Vector, confidence: float
) -> Search:
    """Largest jointly compatible set of pairs, each landmark used at most once."""
    n = len(options)
    gates = [0.0] + [chi2_quantile(confidence, 2 * k) for k in range(1, n + 1)]
    best = [UNPAIRED] * n
    best_size = 0
    best_distance = 0.0
    nodes = 0

    def search(i: int, pairs: list[int], size: int, stack: Stack) -> None:
        nonlocal best, best_size, best_distance, nodes
        nodes += 1
        if i == n:
            if size > best_size or (size == best_size and stack.distance < best_distance):
                best, best_size, best_distance = list(pairs), size, stack.distance
            return
        for option in options[i]:
            if option.landmark in pairs:
                continue
            grown = stacked(stack, option.innovation, covariance, r)
            if grown.distance <= gates[size + 1] and promising(size + n - i, grown.distance):
                search(i + 1, [*pairs, option.landmark], size + 1, grown)
        if promising(size + n - i - 1, stack.distance):
            search(i + 1, [*pairs, UNPAIRED], size, stack)

    def promising(reachable: int, distance: float) -> bool:
        """Can a completion with at most `reachable` pairs still replace the best one? The
        distance only grows along a branch, so an equal size needs a smaller distance now."""
        return reachable > best_size or (reachable == best_size and distance < best_distance)

    search(0, [], 0, EMPTY)
    return Search(best, best_distance, nodes)


@dataclass(frozen=True)
class Frame:
    """One step of a drive: the odometry that arrived (None at the start), the detections
    and their true landmarks (UNPAIRED = false detection), which only Method.GIVEN reads."""

    odom: Twist | None
    detections: tuple[Detection, ...]
    ids: tuple[int, ...]


@dataclass(frozen=True)
class Tracked:
    """Result of one step: the prediction, the pairs chosen from it and the correction."""

    predicted: PoseEstimate
    estimate: PoseEstimate
    pairs: list[int]


def localize(
    frames: Sequence[Frame], landmarks: Sequence[Point], start: PoseEstimate, q: Matrix, r: Vector,
    method: Method, confidence: float,
) -> list[Tracked]:
    """EKF localization with the association chosen by `method` in every step."""
    estimate = start
    track: list[Tracked] = []
    for frame in frames:
        if frame.odom is not None:
            estimate = propagate(estimate, frame.odom, q)
        predicted = estimate
        if method is Method.GIVEN:
            pairs = list(frame.ids)
        else:
            options = [
                compatible(predicted, landmarks, z, r, confidence) for z in frame.detections
            ]
            if method is Method.NEAREST:
                pairs = nearest_neighbor(options)
            else:
                pairs = joint_compatibility(options, predicted.covariance, r, confidence).pairs
        seen = [
            innovation(predicted.pose, landmarks[k], z.range, z.bearing)
            for z, k in zip(frame.detections, pairs, strict=True)
            if k != UNPAIRED
        ]
        estimate = correct(predicted, seen, r)
        track.append(Tracked(predicted, estimate, pairs))
    return track
