"""data_association tests: the factored joint distance against the matrix inverse, the search
against full enumeration, the two landmarks at which the nearest neighbor contradicts
itself, and whole drives with false detections. The C++ mirror pins the same results."""

import dataclasses
import itertools
import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.pose_gaussian import PoseEstimate, innovation
from slam.core.rng import Rng
from slam.core.stats import chi2_quantile
from slam.core.types import Detection, Point, Pose
from slam.demos.demo_common import episode_of
from slam.features.data_association import (
    EMPTY,
    UNPAIRED,
    Candidate,
    Frame,
    Method,
    compatible,
    joint_compatibility,
    localize,
    nearest_neighbor,
    stacked,
)
from slam.maps.loader import load_scenario

R = [0.05**2, 0.03**2]
P = [[0.04, 0.01, 0.002], [0.01, 0.09, -0.004], [0.002, -0.004, 0.02]]


def direct_distance(chosen: list[Candidate], covariance: list[list[float]]) -> float:
    h = np.array([row for c in chosen for row in c.innovation.h])
    y = np.array([v for c in chosen for v in c.innovation.y])
    s = h @ np.array(covariance) @ h.T + np.diag(R * len(chosen))
    return float(y @ np.linalg.solve(s, y))


def crowded(seed: int) -> tuple[PoseEstimate, list[Point], list[Detection]]:
    """Close landmarks seen from a pose that differs from the prediction, one of them a
    false detection."""
    rng = Rng(seed)
    predicted = PoseEstimate(Pose(0.0, 0.0, 0.0), P)
    landmarks = [(3.0 + 0.4 * (k % 2), -0.8 + 0.4 * k) for k in range(5)]
    dx, dy, turn = (rng.gaussian(0.0, s) for s in (0.2, 0.3, 0.14))
    seen = []
    for x, y in landmarks[:4]:
        bearing = math.atan2(y - dy, x - dx) - turn + rng.gaussian(0.0, 0.03)
        seen.append(Detection(bearing, math.hypot(x - dx, y - dy) + rng.gaussian(0.0, 0.05)))
    seen[1] = Detection(rng.gaussian(0.0, 0.3), 3.0)
    return predicted, landmarks, seen


def test_the_stacked_distance_is_the_joint_mahalanobis_distance() -> None:
    predicted, landmarks, seen = crowded(3)
    stack = EMPTY
    chosen: list[Candidate] = []
    for landmark, z in zip(landmarks, seen, strict=False):
        one = innovation(predicted.pose, landmark, z.range, z.bearing)
        grown = stacked(stack, one, P, R)
        assert grown.distance >= stack.distance  # pruning a branch relies on this
        stack = grown
        chosen.append(Candidate(0, one, 0.0))
        assert stack.distance == pytest.approx(direct_distance(chosen, P), rel=1e-9)


@pytest.mark.parametrize("seed", range(1, 9))
def test_the_search_finds_what_full_enumeration_finds(seed: int) -> None:
    predicted, landmarks, seen = crowded(seed)
    options = [compatible(predicted, landmarks, z, R, 0.95) for z in seen]
    best: tuple[int, float, list[int]] = (0, 0.0, [UNPAIRED] * len(seen))
    hypotheses = 0
    for choice in itertools.product(*[[None, *found] for found in options]):
        chosen = [c for c in choice if c is not None]
        used = [c.landmark for c in chosen]
        if len(set(used)) < len(used):
            continue
        hypotheses += 1
        if not chosen:
            continue
        distance = direct_distance(chosen, P)
        if distance > chi2_quantile(0.95, 2 * len(chosen)):
            continue
        if len(chosen) > best[0] or (len(chosen) == best[0] and distance < best[1]):
            pairs = [UNPAIRED if c is None else c.landmark for c in choice]
            best = (len(chosen), distance, pairs)
    found = joint_compatibility(options, P, R, 0.95)
    assert found.pairs == best[2]
    assert found.distance == pytest.approx(best[1])
    assert found.nodes <= 4 * hypotheses


def test_the_nearest_neighbor_contradicts_itself_under_a_heading_error() -> None:
    """Two landmarks 0.5 m apart at 2 m, both seen with a heading error of 0.2 rad: both
    detections are nearest to the same landmark, and those two pairs exclude each other."""
    landmarks = [(2 * math.cos(b), 2 * math.sin(b)) for b in (0.125, -0.125)]
    covariance = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.15**2]]
    predicted = PoseEstimate(Pose(0.0, 0.0, 0.0), covariance)
    seen = [Detection(b - 0.2, 2.0) for b in (0.125, -0.125)]
    options = [compatible(predicted, landmarks, z, R, 0.95) for z in seen]
    assert nearest_neighbor(options) == [1, 1]
    # By hand: with a = 0.0234 and b = 0.0225 the joint covariance of the bearings has the
    # eigenvalues a + b and a - b.
    contradiction = [options[0][0], options[1][0]]
    assert direct_distance(contradiction, covariance) == pytest.approx(
        0.15**2 / 2 / 0.0459 + 0.25**2 / 2 / 0.0009
    )
    found = joint_compatibility(options, covariance, R, 0.95)
    assert found.pairs == [0, 1]
    assert found.distance == pytest.approx(2 * 0.2**2 / 0.0459)


def test_a_detection_far_from_every_landmark_stays_unpaired() -> None:
    predicted, landmarks, _ = crowded(1)
    options = [compatible(predicted, landmarks, Detection(3.0, 1.0), R, 0.95)]
    assert options == [[]]
    assert nearest_neighbor(options) == [UNPAIRED]
    assert joint_compatibility(options, P, R, 0.95).pairs == [UNPAIRED]
    assert joint_compatibility([], P, R, 0.95).pairs == []


def drive(seed: int, method: Method) -> tuple[int, float]:
    """Wrong pairs and final position error of one drive with strong heading noise."""
    sc = load_scenario(SCENARIO_DIR / "office01_unknown_ids.yaml")
    episode = episode_of(dataclasses.replace(sc, seed=seed, sigma_theta=0.14))
    assert episode.landmarks is not None
    frames = [Frame(s.odom, s.detections or (), s.detection_ids or ()) for s in episode.steps]
    zero = [[0.0] * 3 for _ in range(3)]
    q = [[0.05**2, 0.0, 0.0], [0.0, 0.05**2, 0.0], [0.0, 0.0, 0.14**2]]
    start = PoseEstimate(episode.steps[0].gt, zero)
    track = localize(frames, episode.landmarks, start, q, R, method, 0.95)
    wrong = sum(
        pair not in (UNPAIRED, true)
        for frame, step in zip(frames, track, strict=True)
        for true, pair in zip(frame.ids, step.pairs, strict=True)
    )
    end, gt = track[-1].estimate.pose, episode.steps[-1].gt
    return wrong, math.hypot(end.x - gt.x, end.y - gt.y)


def test_joint_compatibility_makes_fewer_wrong_pairs_over_whole_drives() -> None:
    results = {m: [drive(seed, m) for seed in range(1, 21)] for m in Method}
    wrong = {m: sum(w for w, _ in runs) for m, runs in results.items()}
    lost = {m: sum(error > 0.5 for _, error in runs) for m, runs in results.items()}
    assert wrong[Method.GIVEN] == 0 and lost[Method.GIVEN] == 0
    assert wrong[Method.JOINT] < 0.5 * wrong[Method.NEAREST]
    assert lost[Method.JOINT] <= lost[Method.NEAREST]


def test_pinned_values() -> None:
    predicted, landmarks, seen = crowded(3)
    options = [compatible(predicted, landmarks, z, R, 0.95) for z in seen]
    found = joint_compatibility(options, P, R, 0.95)
    assert nearest_neighbor(options) == [0, 4, 2, 3]
    assert (found.pairs, found.nodes) == ([0, 4, 2, 3], 8)
    assert found.distance == 8.646226406981077
