"""visual_slam: the map, visual odometry and ORB-SLAM. Accuracy, the exact limit, the free
scale of one camera, what a loop closure corrects, and the parameters."""

import io
import json
import math
from dataclasses import replace

import pytest
from conftest import SCENARIO_DIR, config

from slam.core import similarity
from slam.core.estimator import Capability
from slam.core.metrics import aligned_ate_rmse, evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.rng import Rng
from slam.core.se3 import IDENTITY, act, compose, inverse
from slam.core.trace import TraceRecorder
from slam.core.types import CameraConfig, Episode, EstimateResult, Feature, Pose3, Vec3
from slam.demos.demo_common import episode_of
from slam.maps.loader import Scenario, load_scenario
from slam.visual_slam.feature_map import FeatureMap, Settings, described
from slam.visual_slam.front_end import VisualEstimator
from slam.visual_slam.orb_slam import OrbSlam
from slam.visual_slam.visual_odometry import VisualOdometry

ESTIMATORS = {"visual_odometry": VisualOdometry, "orb_slam": OrbSlam}
ORIGIN = Pose3(IDENTITY, (0.0, 0.0, 0.0))


@pytest.fixture(scope="module")
def scenario() -> Scenario:
    return load_scenario(SCENARIO_DIR / "room03_camera_loop.yaml")


@pytest.fixture(scope="module")
def episode(scenario: Scenario) -> Episode:
    return episode_of(scenario)


def _params(name: str, episode: Episode | None = None, **values: object) -> ParamSet:
    params = ParamSet.from_yaml(config(name))
    if episode is not None:
        start = episode.steps[0].gt
        params.set("x0", start.x)
        params.set("y0", start.y)
        params.set("theta_deg", math.degrees(start.theta))
    for key, value in values.items():
        params.set(key, value)
    return params


def _run(name: str, episode: Episode, **values: object) -> tuple[VisualEstimator, EstimateResult]:
    estimator = ESTIMATORS[name](_params(name, episode, **values))
    return estimator, estimator.run(episode)


def _aligned(result: EstimateResult, episode: Episode, with_scale: bool) -> float:
    return aligned_ate_rmse(list(result.poses), [s.gt for s in episode.steps], with_scale)


def _exact(scenario: Scenario, seed: int = 42) -> Episode:
    assert scenario.camera is not None
    camera = replace(
        scenario.camera, sigma_pixel=0.0, p_detect=1.0, p_outlier=0.0, false_rate=0.0,
        descriptor_flip=0.0,
    )  # fmt: skip
    return episode_of(replace(scenario, camera=camera, seed=seed))


def _shortened(episode: Episode, steps: int) -> Episode:
    return replace(episode, steps=episode.steps[:steps])


# --- the published runs ---


@pytest.fixture(scope="module")
def published(episode: Episode) -> tuple[OrbSlam, EstimateResult, list[dict[str, object]]]:
    out = io.StringIO()
    slam = OrbSlam(_params("orb_slam", episode))
    result = slam.run(episode, TraceRecorder(out))
    return slam, result, [json.loads(line) for line in out.getvalue().splitlines()]


def _check(estimator: VisualEstimator, metrics: dict[str, float], ate: float, rpe: float) -> None:
    assert metrics["ate_rmse"] == pytest.approx(ate, abs=1e-9)
    assert metrics["rpe_rmse"] == pytest.approx(rpe, abs=1e-9)
    assert estimator.lost == []


def test_the_published_run_of_visual_odometry(episode: Episode) -> None:
    odometry, result = _run("visual_odometry", episode)
    _check(odometry, evaluate(result, episode), 0.017494702888387077, 0.01643459053446802)
    assert len(odometry.camera_poses()) == len(episode.steps)


def test_the_published_run_of_orb_slam(published, episode: Episode) -> None:
    slam, result, _ = published
    _check(slam, evaluate(result, episode), 0.02789279670103378, 0.014366453063211966)


@pytest.mark.parametrize("name", list(ESTIMATORS))
def test_exact_pixels_give_the_true_trajectory(name: str, scenario: Scenario) -> None:
    exact = _exact(scenario)
    assert evaluate(_run(name, exact)[1], exact)["ate_rmse"] < 1e-6


def test_one_camera_leaves_the_scale_open(scenario: Scenario) -> None:
    exact = _shortened(_exact(scenario), 16)
    truth = [s.camera_gt.t for s in exact.steps if s.camera_gt is not None]
    scales = []
    for length in (0.2, 0.6):
        mono, _ = _run("visual_odometry", exact, camera_mode="monocular", first_translation=length)
        centers = [p.t for p in mono.camera_poses()]
        fit = similarity.align_points(centers, truth, with_scale=True)
        # The shape is right and only the size depends on the assumed length. This holds for
        # the camera. The body keeps its metric distance from the camera at every scale.
        pairs = zip(centers, truth, strict=True)
        assert max(math.dist(similarity.act(fit, c), x) for c, x in pairs) < 1e-4
        scales.append(fit.s)
    assert scales[0] / scales[1] == pytest.approx(3.0, rel=1e-3)


def test_adjustment_keeps_the_length_of_the_start(episode: Episode) -> None:
    # The window covers the whole map, so only keyframe 0 is fixed and noisy pixels leave the
    # scale open in every adjustment.
    mono, _ = _run(
        "visual_odometry", _shortened(episode, 14), camera_mode="monocular", window=50,
        first_translation=0.4,
    )  # fmt: skip
    origin, *later = (k.pose.t for k in mono.map.keyframes)
    assert len(later) > 5
    assert any(math.dist(origin, t) == pytest.approx(0.4, abs=1e-12) for t in later)


def test_a_loop_closure_corrects_the_drift_of_the_scale(episode: Episode) -> None:
    closed, result = _run("orb_slam", episode, camera_mode="monocular")
    assert isinstance(closed, OrbSlam)
    assert any(abs(loop.corrected.s - 1.0) > 0.03 for loop in closed.loops)
    # 12 cm without the loops. The C++ mirror of this test runs both.
    assert _aligned(result, episode, True) < 0.03


# --- graphs of ORB-SLAM ---


def test_the_graphs_follow_from_shared_points(episode: Episode) -> None:
    slam, _ = _run("orb_slam", _shortened(episode, 12), loop_closing=False)
    assert isinstance(slam, OrbSlam)
    count = len(slam.map.keyframes)
    for k in range(count):
        mine = {p for p in slam.map.keyframes[k].points if p >= 0}
        found = slam.covisible(k, 1)
        assert found == sorted(found, key=lambda e: (-e[0], e[1]))
        for shared, i in found:
            assert shared == len(mine & {p for p in slam.map.keyframes[i].points if p >= 0})
        assert set(slam.neighborhood(k)) <= set(slam.local_map(k))
    edges = slam.essential_graph()
    assert slam.parents[0] == -1 and len(edges) >= count - 1
    assert {(p, k) for k, p in enumerate(slam.parents) if p >= 0} <= set(edges)
    # Without bags of words nothing was compared with the past.
    assert slam.loops == []


def test_keyframe_0_stays_the_origin_after_loop_closures(published, episode: Episode) -> None:
    slam, _, _ = published
    assert len(slam.loops) >= 2
    truth = episode.steps[0].camera_gt
    first = slam.map.keyframes[0].pose
    assert truth is not None
    assert first.t == pytest.approx(truth.t, abs=1e-12)
    assert first.r == pytest.approx(truth.r, abs=1e-12)
    # The loops join the end of the drive to its start.
    keyframes = slam.map.keyframes
    assert max(keyframes[x.newest].step - keyframes[x.earlier].step for x in slam.loops) > 30


def test_the_trace_shows_the_map_and_the_loops(published, episode: Episode) -> None:
    slam, _, events = published
    kinds = [e["event"] for e in events]
    assert kinds.count("pose3_estimated") == len(episode.steps)
    assert kinds.count("constraint_added") == len(slam.loops)
    assert kinds.count("points_updated") == len(slam.map.keyframes)
    assert kinds[-1] == "trajectory_found"


# --- losing track ---


def _blind(episode: Episode, steps: range) -> Episode:
    changed = [replace(s, features=()) if s.t in steps else s for s in episode.steps]
    return replace(episode, steps=changed)


def test_blind_frames_are_bridged_by_the_last_motion(scenario: Scenario) -> None:
    exact = _shortened(_exact(scenario), 10)
    blind = _blind(exact, range(4, 5))
    stereo, result = _run("visual_odometry", blind)
    assert stereo.lost == [4]
    assert evaluate(result, blind)["ate_rmse"] < 0.05
    mono, _ = _run("orb_slam", blind, camera_mode="monocular")
    assert 4 in mono.lost
    # One camera does not turn a frame without matches into a keyframe.
    assert 4 not in [k.step for k in mono.map.keyframes]


def test_a_long_loss_keeps_the_last_motion(scenario: Scenario) -> None:
    # The rounding errors of the prediction must not grow while no frame is tracked.
    exact = _exact(scenario)
    blind = _blind(exact, range(8, len(exact.steps)))
    mono, _ = _run("visual_odometry", blind, camera_mode="monocular")
    assert mono.lost == list(range(8, len(exact.steps)))
    poses = mono.camera_poses()
    first, last = (compose(inverse(poses[k]), poses[k + 1]) for k in (6, len(poses) - 2))
    assert last.r == pytest.approx(first.r, abs=1e-9)
    assert last.t == pytest.approx(first.t, abs=1e-9)


def test_no_map_without_parallax(scenario: Scenario) -> None:
    exact = _shortened(_exact(scenario), 5)
    same = exact.steps[0].features
    still = replace(exact, steps=[replace(s, features=same) for s in exact.steps])
    mono, result = _run("visual_odometry", still, camera_mode="monocular", first_translation=0.3)
    assert mono.map.keyframes == [] and len(result.poses) == 5
    assert result.poses[-1] == pytest.approx(result.poses[0])


# --- the map ---

CAMERA = CameraConfig(
    width=640, height=480, fx=400.0, fy=400.0, cx=320.0, cy=240.0, depth_min=0.0,
    depth_max=math.inf, sigma_pixel=1.0, baseline=0.1,
)  # fmt: skip


def _feature(pose: Pose3, point: Vec3, name: int, stereo: bool = True) -> Feature:
    x, y, z = act(inverse(pose), point)
    u, v = 400.0 * x / z + 320.0, 400.0 * y / z + 240.0
    rng = Rng(1000 + name)
    words = tuple(rng.next_u64() & 0xFFFFFFFF for _ in range(8))
    return Feature(u, v, u_right=u - 40.0 / z if stereo else None, descriptor=words)


def _map(**values: object) -> FeatureMap:
    settings = Settings.of(_params("visual_odometry", **values))
    return FeatureMap(replace(settings, camera=CAMERA, min_disparity=1.0))


def test_a_stereo_point_and_its_error() -> None:
    known = _map()
    point = (0.5, -0.2, 3.0)
    k = known.add_keyframe(0, ORIGIN, (_feature(ORIGIN, point, 1),), [])
    assert known.add_stereo_points(k) == 1
    assert known.points[0].position == pytest.approx(point)
    assert known.error(ORIGIN, (0.0, 0.0, -1.0), _feature(ORIGIN, point, 1)) == math.inf
    # Too small a disparity gives no usable depth, and neither does a missing right column.
    far = known.add_keyframe(1, ORIGIN, (_feature(ORIGIN, (0.0, 0.0, 80.0), 2),
                                         _feature(ORIGIN, point, 3, stereo=False)), [])  # fmt: skip
    assert known.add_stereo_points(far) == 0


def test_association_adds_observations_and_drops_contradictions() -> None:
    known = _map()
    a, b = (0.5, -0.2, 3.0), (-0.4, 0.1, 2.5)
    moved = compose(ORIGIN, Pose3(IDENTITY, (0.2, 0.0, 0.0)))
    known.add_keyframe(0, ORIGIN, (_feature(ORIGIN, a, 1), _feature(ORIGIN, b, 2)), [])
    known.add_stereo_points(0)
    # The second feature has the descriptor of point 1 and the pixel of another place.
    other = _feature(moved, b, 2).descriptor
    wrong = replace(_feature(moved, (1.0, 0.5, 2.0), 9), descriptor=other)
    known.add_keyframe(1, moved, (_feature(moved, a, 1), wrong), [])
    known.associate(1, [0, 1])
    assert known.points[0].seen == {0: 0, 1: 0}
    assert 1 not in known.points and known.keyframes[0].points[1] == -1
    # A point confirmed twice survives a contradiction, and the feature makes no new point.
    bad = replace(wrong, descriptor=_feature(moved, a, 1).descriptor)
    known.add_keyframe(2, moved, (bad, _feature(moved, a, 1), _feature(moved, a, 1)), [])
    known.associate(2, [0])
    assert known.points[0].seen == {0: 0, 1: 0, 2: 1}
    assert known.add_stereo_points(2) == 0


def test_merging_two_points_joins_their_observations() -> None:
    known = _map()
    a = (0.5, -0.2, 3.0)
    for step in range(3):
        known.add_keyframe(step, ORIGIN, (_feature(ORIGIN, a, 1),), [])
        known.add_stereo_points(step)
    known.merge_similar(1, [0])
    assert known.points[0].seen == {0: 0, 1: 0} and 1 not in known.points
    known.merge(1, 0)  # no longer exists
    known.merge(2, 0)
    assert known.points[0].seen == {0: 0, 1: 0, 2: 0}
    # Two features of one keyframe cannot show the same point: the first one stays.
    k = known.add_keyframe(3, ORIGIN, (_feature(ORIGIN, a, 1), _feature(ORIGIN, a, 1)), [(0, 0)])
    known.add_stereo_points(k)
    known.merge(3, 0)
    assert known.keyframes[k].points == [0, -1] and list(known.points) == [0]


def test_too_few_matches_give_no_pose() -> None:
    known = _map()
    features = tuple(_feature(ORIGIN, (0.1 * i, 0.0, 3.0), i) for i in range(3))
    known.add_keyframe(0, ORIGIN, features, [])
    known.add_stereo_points(0)
    assert known.locate(features, [0, 1, 2], Rng(1)) is None
    assert known.refine(ORIGIN, features, [(0, 0), (1, 1)]) is None


# --- inputs and parameters ---


def test_what_the_estimators_need() -> None:
    needed = VisualOdometry(_params("visual_odometry")).required_capabilities()
    assert needed == {
        Capability.CAMERA, Capability.CAMERA_DESCRIPTORS, Capability.CAMERA_STEREO
    }  # fmt: skip
    mono = OrbSlam(_params("orb_slam", camera_mode="monocular")).required_capabilities()
    assert Capability.CAMERA_STEREO not in mono


def test_inputs_without_descriptors_or_camera_are_refused(episode: Episode) -> None:
    with pytest.raises(ValueError, match="descriptors"):
        described(Feature(1.0, 2.0))
    with pytest.raises(ValueError, match="needs a camera"):
        _run("visual_odometry", replace(episode, body_camera=None))
    empty = replace(episode, steps=[replace(episode.steps[0], features=None)])
    with pytest.raises(ValueError, match="image features"):
        _run("orb_slam", empty)


@pytest.mark.parametrize(
    ("name", "key", "value"),
    [
        ("visual_odometry", "camera_mode", "rgbd"),
        ("visual_odometry", "window", 1),
        ("visual_odometry", "keyframe_ratio", 1.5),
        ("orb_slam", "vocabulary_branching", 1),
        ("orb_slam", "min_inliers", 3),
        ("orb_slam", "search_radius", 0.0),
    ],
)
def test_parameters_outside_their_range_are_refused(name: str, key: str, value: object) -> None:
    params = ParamSet.from_yaml(config(name))
    with pytest.raises(ParamError):
        params.set(key, value)
    assert params.section == "visual_slam"
