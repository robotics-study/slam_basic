"""lidar_odometry.loam: the residuals and their share of the sweep, the ground variant, and the
published runs."""

import io
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config, square_room

from slam.core.alignment import Floats, moved
from slam.core.deskew import constant_velocity, deskew
from slam.core.estimator import Capability, check_capabilities
from slam.core.kdtree import KdTree
from slam.core.lidar_features import Pairs, extract
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.se3 import compose, inverse, se3_exp, se3_log
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, Pose3
from slam.demos.demo_common import episode_of
from slam.lidar_odometry.loam import (
    STILL,
    Loam,
    Solver,
    align,
    ground_returns,
    line_pairs,
    plane_pairs,
)
from slam.maps.loader import load_scenario

TRUE = se3_exp((0.05, -0.04, 0.03), (0.01, -0.02, 0.03))
# (ATE, RPE) over the first four seconds of the hall.
PINNED = {
    "loam": (0.033967632051640446, 0.010767892123136006),
    "lego_loam": (0.07974453122071015, 0.039881222196392715),
}
SOLVER = Solver((0.1, 0.1), 50.0, 0.0, 1e-10, 40)


@pytest.fixture(scope="module")
def episodes() -> dict[str, Episode]:
    return {
        name: episode_of(load_scenario(SCENARIO_DIR / f"{name}.yaml"))
        for name in ("hall01_lidar_loop", "corridor04_lidar_degenerate")
    }


def _params(**values: str | float | int) -> ParamSet:
    params = ParamSet.from_yaml(config("loam"))
    for name, value in values.items():
        params.set(name, value)
    return params


def _first(episode: Episode, steps: int) -> Episode:
    return replace(episode, steps=episode.steps[:steps])


def _apart(a: Pose3, b: Pose3) -> float:
    rho, phi = se3_log(compose(inverse(a), b))
    return max(abs(v) for v in (*rho, *phi))


def test_ground_is_flat_and_below_the_sensor() -> None:
    points, ring, column = square_room()
    ground = ground_returns(points, ring, column, 8)
    floor = np.isclose(points[:, 2], -1.0)
    assert ground[floor].all()
    # The foot of a wall seen just behind the floor passes the slope test as well.
    assert np.max(points[ground, 2]) < -0.85
    assert not ground_returns(points[:0], ring[:0], column[:0], 8).any()


def test_planes_from_the_ground_and_edges_from_the_rest() -> None:
    points, ring, column = square_room()
    split = extract(points, ring, 5, 0.03, 0.4, ground_returns(points, ring, column, 8))
    assert split.ground[split.planes].all() and len(split.planes) > 10
    assert not split.ground[split.edges].any()


def test_lines_and_planes_through_targets() -> None:
    edges = np.array([[1.0, 0.0, 0.0], [1.0, 0.0, 1.0], [1.0, 0.0, 9.0], [5.0, 5.0, 0.0]])
    ring = np.array([0, 1, 9, 5])
    y = np.array([[1.3, 0.4, 0.2], [5.0, 5.0, 0.1], [9.0, 9.0, 9.0]])
    got = line_pairs(y, edges, ring, KdTree(edges), 1.0)
    # The second feature has no target on a ring close to its own, the third none in reach.
    assert got.who.tolist() == [0]
    assert np.allclose(got.projector, [[1.0, 0.0, 0.0, 1.0, 0.0, 0.0]])
    e = y[0] - got.q[0]
    assert math.isclose(e[0] * e[0] + e[1] * e[1], 0.25)

    planes = np.array([[0.0, 0, 0], [1.0, 0, 0], [0.0, 1, 0], [2.0, 0, 0], [8.0, 8, 0]])
    ring = np.array([0, 0, 1, 0, 6])
    flat = plane_pairs(np.array([[0.1, 0.1, 0.5], [8.0, 8.0, 0.1]]), planes, ring,
                       KdTree(planes), 1.0)
    assert flat.who.tolist() == [0]
    assert np.allclose(flat.projector, [[0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
    # Three targets on one line span no plane.
    line = np.array([[0.0, 0, 0], [1.0, 0, 0], [2.0, 0, 0]])
    assert not len(plane_pairs(y[:1] * 0.1, line, np.array([0, 0, 1]), KdTree(line), 1.0).who)


def _corners() -> tuple[Floats, Floats, Pairs, Pairs]:
    """Features on three vertical lines and three planes, with their true lines and planes."""
    rng = np.random.default_rng(5)
    z = rng.uniform(-1.0, 1.0, 30)
    at = np.array([[3.0, 3.0], [-3.0, 3.0], [-3.0, -3.0]])[np.arange(30) % 3]
    edges = np.concatenate([at, z[:, None]], axis=1)
    planes = rng.uniform(-3.0, 3.0, (60, 3))
    normal = np.eye(3)[np.arange(60) % 3]
    planes[normal == 1.0] = -1.5
    projectors = np.array([[1.0, 0, 0, 0, 0, 0], [0, 0, 0, 1, 0, 0], [0, 0, 0, 0, 0, 1]])
    lines = Pairs(np.arange(30), np.concatenate([at, np.zeros((30, 1))], axis=1),
                  np.tile([1.0, 0, 0, 1, 0, 0], (30, 1)))
    flats = Pairs(np.arange(60), np.full((60, 3), -1.5), projectors[np.arange(60) % 3])
    return edges, planes, lines, flats


@pytest.mark.parametrize("two_steps", [False, True])
def test_the_alignment_recovers_the_pose(two_steps: bool) -> None:
    edges, planes, lines, flats = _corners()
    own = [moved(inverse(TRUE), part) for part in (edges, planes)]
    if two_steps:  # as in LeGO-LOAM, where all planes are ground
        ground = np.arange(60) % 3 == 2
        own[1] = own[1][ground]
        flats = Pairs(np.arange(20), flats.q[ground], flats.projector[ground])

    def pair(y: Floats, line: bool) -> Pairs:
        if len(y):
            return lines if line else flats
        return Pairs(np.empty(0, dtype=np.int64), np.empty((0, 3)), np.empty((0, 6)))

    got = align(STILL, lambda t: (moved(t, own[0]), moved(t, own[1])), pair,
                (np.ones(30), np.ones(len(own[1]))), SOLVER, two_steps)
    # The two steps run one after the other, so what the first leaves in z, roll and pitch
    # because x, y and yaw were still wrong is not corrected any more.
    assert _apart(got.pose, TRUE) < (5e-3 if two_steps else 1e-8)
    assert got.rank == (3 if two_steps else 6)


def test_the_joint_solution_uses_the_share_of_the_sweep() -> None:
    """Features measured at different times of the sweep. With the share in the Jacobian the
    iteration converges to the motion, which also corrects the distortion."""
    edges, planes, lines, flats = _corners()
    period = 0.1
    offsets = [-np.linspace(0.09, 0.0, len(part)) for part in (edges, planes)]
    pose_at = constant_velocity(TRUE, period)
    raw = [
        deskew(moved(inverse(TRUE), part), o, lambda d: inverse(pose_at(d)))
        for part, o in zip((edges, planes), offsets, strict=True)
    ]

    def place(motion: Pose3) -> tuple[Floats, Floats]:
        at = constant_velocity(motion, period)
        a, b = (moved(motion, deskew(p, o, at)) for p, o in zip(raw, offsets, strict=True))
        return a, b

    share = (1.0 + offsets[0] / period, 1.0 + offsets[1] / period)
    got = align(STILL, place, lambda _, line: lines if line else flats, share, SOLVER)
    assert _apart(got.pose, TRUE) < 1e-8


def test_the_share_does_not_change_the_threshold() -> None:
    """The step of a joint solution is larger, but H is divided by the weights that entered it.
    A direction that is determined with whole shares is also determined with half of them."""
    edges, planes, lines, flats = _corners()
    once = replace(SOLVER, max_iterations=1)
    whole, half = (
        align(STILL, lambda t: (moved(t, edges), moved(t, planes)),
              lambda _, line: lines if line else flats,
              (np.full(30, s), np.full(60, s)), once)
        for s in (1.0, 0.5)
    )
    assert np.allclose(half.information, whole.information, rtol=1e-14, atol=1e-14)


def test_no_usable_pairs_leave_the_pose() -> None:
    edges, planes, lines, flats = _corners()
    none = Pairs(np.empty(0, dtype=np.int64), np.empty((0, 3)), np.empty((0, 6)))
    ones = (np.ones(30), np.ones(60))
    got = align(TRUE, lambda _: (edges, planes), lambda _y, _l: none, ones, SOLVER)
    assert got.pose == TRUE and got.poses == ()
    # Every distance is beyond the cutoff of the bisquare weight.
    far = align(TRUE, lambda _: (edges + 50.0, planes + 50.0),
                lambda _, line: lines if line else flats, ones, replace(SOLVER, cutoff=1.0))
    assert far.pose == TRUE and far.poses == ()


def test_the_published_defaults_and_their_ranges() -> None:
    params = _params()
    assert params.section == "lidar_odometry"
    assert params.get_string("variant") == "loam" and params.get_int("map_every") == 10
    assert params.scenarios == ["hall01_lidar_loop", "corridor04_lidar_degenerate"]
    bad: list[tuple[str, str | float]] = [
        ("variant", "lio_sam"), ("window", 0), ("curvature", 0.0), ("map_every", 0),
    ]
    for name, value in bad:
        with pytest.raises(ParamError):
            params.set(name, value)


def test_what_the_estimator_needs() -> None:
    needed = Loam(_params()).required_capabilities()
    assert needed == {Capability.LIDAR}
    with pytest.raises(ValueError, match="loam needs lidar"):
        check_capabilities("loam", needed, {Capability.IMU})


def test_the_first_steps_of_the_hall(episodes: dict[str, Episode]) -> None:
    """Pinned to the double, as in the C++ test of the same name."""
    episode = _first(episodes["hall01_lidar_loop"], 41)
    got = {
        name: evaluate(Loam(_params(variant=name)).run(episode, None), episode)
        for name in PINNED
    }
    assert {name: (m["ate_rmse"], m["rpe_rmse"]) for name, m in got.items()} == PINNED


def test_the_joint_solution_returns_the_error_of_the_previous_motion(
    episodes: dict[str, Episode],
) -> None:
    """The targets are corrected with the previous motion and the points with the unknown one,
    so an error of the previous motion comes back with the opposite sign."""
    episode = _first(episodes["hall01_lidar_loop"], 21)
    joint = evaluate(Loam(_params(distortion="joint")).run(episode, None), episode)
    predicted = evaluate(Loam(_params()).run(episode, None), episode)
    assert joint["rpe_rmse"] > 3.0 * predicted["rpe_rmse"]


def test_mapping_corrects_the_odometry(episodes: dict[str, Episode]) -> None:
    episode = _first(episodes["hall01_lidar_loop"], 51)
    mapped = evaluate(Loam(_params(map_every=5)).run(episode, None), episode)
    alone = evaluate(Loam(_params(map_every=1000)).run(episode, None), episode)
    assert mapped["ate_rmse"] < 0.6 * alone["ate_rmse"]


def test_the_trace_holds_both_poses(episodes: dict[str, Episode]) -> None:
    episode = _first(episodes["hall01_lidar_loop"], 3)
    buffer = io.StringIO()
    result = Loam(_params()).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    assert [e["event"] for e in events] == ["step_observed", "pose_estimated",
                                            "pose3_estimated"] * 3
    assert episode.start is not None
    assert events[2]["pose3"][:3] == list(episode.start.pose.t)
    for event, pose in zip(events[1::3], result.poses, strict=True):
        assert event["pose"] == [pose.x, pose.y, pose.theta]
