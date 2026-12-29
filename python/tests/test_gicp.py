"""registration.gicp: the three residuals on planes sampled at different points, the
directions a corridor leaves open, and the published runs."""

import io
import json
import math
from dataclasses import replace

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.alignment import Floats, moved, symmetric_eigen
from slam.core.estimator import Capability, check_capabilities
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.se3 import compose, inverse, se3_exp, se3_log
from slam.core.trace import TraceRecorder
from slam.core.types import Episode
from slam.demos.demo_common import episode_of
from slam.maps.loader import load_scenario
from slam.registration.gicp import (
    STILL,
    Alignment,
    Gicp,
    Settings,
    Surface,
    align,
    information,
)

TRUE = se3_exp((0.12, -0.08, 0.05), (0.02, -0.03, 0.05))


def _planes(seed: int, normals: str = "xyz", count: int = 500) -> Floats:
    """Points on the planes x = 3, y = -2 and z = -1. They stay away from the lines where the
    planes meet, so that no neighborhood holds points of two planes."""
    rng = np.random.default_rng(seed)
    parts = []
    for axis, at in (("x", 3.0), ("y", -2.0), ("z", -1.0)):
        if axis in normals:
            p = rng.uniform(-0.3, 2.3, (count, 3))
            p[:, "xyz".index(axis)] = at
            parts.append(p)
    return np.concatenate(parts)


def _error(got: Alignment) -> float:
    rho, phi = se3_log(compose(inverse(TRUE), got.pose))
    return max(abs(v) for v in (*rho, *phi))


def _run(residual: str, target: Floats, source: Floats, **changes: float) -> Alignment:
    settings = replace(Settings(residual=residual), **changes)  # type: ignore[arg-type]
    own = Surface(source, 20)
    return align(source, own.normals, Surface(target, 20), STILL, settings)


@pytest.fixture(scope="module")
def episodes() -> dict[str, Episode]:
    return {
        name: episode_of(load_scenario(SCENARIO_DIR / f"{name}.yaml"))
        for name in ("hall01_lidar_loop", "corridor04_lidar_degenerate")
    }


def _params(**values: str | float | int) -> ParamSet:
    params = ParamSet.from_yaml(config("gicp"))
    for name, value in values.items():
        params.set(name, value)
    return params


def _first(episode: Episode, steps: int) -> Episode:
    return replace(episode, steps=episode.steps[:steps])


def test_all_residuals_are_exact_when_both_scans_hold_the_same_points() -> None:
    """Without noise and with true correspondences, every residual has its zero at the true
    pose. The motion is smaller than half the spacing of the points."""
    axis = np.arange(-2.0, 2.5, 0.5)
    a, b = (g.ravel() for g in np.meshgrid(axis, axis))
    c = np.full(len(a), 3.0)
    target = np.concatenate([
        np.stack([c, a, b], axis=1), np.stack([a, -c, b], axis=1), np.stack([a, b, -c], axis=1),
    ])
    source = moved(inverse(TRUE), target)
    for residual in ("point_to_point", "point_to_plane", "gicp"):
        assert _error(_run(residual, target, source, max_iterations=200)) < 1e-7, residual


def test_planes_sampled_elsewhere() -> None:
    """The two scans never hold the same point. Distances along the planes are then spurious:
    point-to-point keeps an error of millimeters even with this many points, point-to-plane is
    exact, and gicp, which still uses the distances along the plane a little, comes close."""
    target, source = _planes(1), moved(inverse(TRUE), _planes(2))
    errors = {
        residual: _error(_run(residual, target, source, max_iterations=60, d_max=0.5))
        for residual in ("point_to_point", "point_to_plane", "gicp")
    }
    assert errors["point_to_point"] > 0.004
    assert errors["gicp"] < 1e-4
    assert errors["point_to_plane"] < 1e-12


def _box(counts: tuple[int, int, int], spread: float, seed: int) -> Floats:
    """`counts[k]` points on each of the two faces of a cube whose normal is axis k."""
    rng = np.random.default_rng(seed)
    faces = []
    for axis, count in enumerate(counts):
        for side in (-2.0, 2.0):
            face = rng.uniform(-spread, spread, (count, 3))
            face[:, axis] = side
            faces.append(face)
    return np.concatenate(faces)


def test_an_iteration_of_point_to_point_removes_the_share_of_its_plane() -> None:
    """On densely sampled orthogonal planes the pairs of the other planes slide along, so an
    offset along axis k shrinks by the share of points on the planes with normal k."""
    counts = (300, 150, 50)
    target = Surface(_box((20000, 20000, 20000), 2.0, 1), 3)
    source = _box(counts, 1.5, 2)
    start = se3_exp((0.1, 0.1, 0.1), (0.0, 0.0, 0.0))
    settings = Settings(residual="point_to_point", max_iterations=4, eps=0.0)
    got = align(source, source, target, start, settings)
    for k, count in enumerate(counts):
        left = got.history[3].pose.t[k] / 0.1
        assert left == pytest.approx((1.0 - count / sum(counts)) ** 3, abs=0.03)


def test_the_normal_matrix_of_a_corridor() -> None:
    """Sixteen points on the walls, the floor and the ceiling of a corridor along x, and four
    more on an end wall. Only the end wall gives information along x."""
    walls = [(x, y, z) for x in (-4.0, 4.0) for y in (-1.25, 1.25) for z in (-1.0, 1.0)]
    floors = [(x, y, z) for x in (-4.0, 4.0) for y in (-0.5, 0.5) for z in (-1.35, 1.35)]
    end = [(12.0, y, z) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]
    normals = np.array([[0.0, 1, 0]] * 8 + [[0.0, 0, 1]] * 8 + [[1.0, 0, 0]] * 4)
    for count, want in ((16, [0.0, 8, 8, 10, 128, 128]), (20, [4.0, 8, 8, 10, 129, 129])):
        points = np.array(walls + floors + end)[:count]
        surface = Surface(points, 3)
        surface.normals[:] = normals[:count]
        settings = Settings(residual="point_to_plane", sigma=1.0, max_iterations=1)
        got = align(points, normals[:count], surface, STILL, settings).history[0].information
        assert np.allclose(got, np.diag(want))


def test_the_information_matrix_and_its_special_cases() -> None:
    n = np.array([[0.0, 0.6, 0.8]])
    pose = se3_exp((0.0, 0.0, 0.0), (0.3, 0.0, 0.0))
    assert np.allclose(information("point_to_point", 0.5, pose, n, n), [[4, 0, 0, 4, 0, 4]])
    plane = information("point_to_plane", 0.5, pose, n, n)
    assert np.allclose(plane, 4.0 * np.array([[0, 0, 0, 0.36, 0.48, 0.64]]))
    # Equal normals: variance 2 sigma^2 along the normal and 2 m^2 across it.
    same = information("gicp", 0.1, STILL, n, n)
    values, axes = symmetric_eigen(same)
    assert np.allclose(values, [[1.0 / 0.02, 0.5, 0.5]]) and np.allclose(abs(axes[0, 0] @ n[0]), 1)


@pytest.mark.parametrize("angle", [0.1, 0.8, math.pi / 2])
def test_normals_that_differ_by_an_angle(angle: float) -> None:
    """With the angle t between the normals the eigenvalues of C_A + C_B are 2, along the
    line where the planes meet, and 2 - (1 - s^2) (1 +- cos t), along the sum and the
    difference of the normals."""
    sigma = 0.1
    na = np.array([[math.cos(angle / 2), math.sin(angle / 2), 0.0]])
    nb = np.array([[math.cos(angle / 2), -math.sin(angle / 2), 0.0]])
    values, axes = symmetric_eigen(information("gicp", sigma, STILL, na, nb))
    flat = 1.0 - sigma * sigma
    c = math.cos(angle)
    want = [1.0 / (2.0 - flat * (1.0 + c)), 1.0 / (2.0 - flat * (1.0 - c)), 0.5]
    assert np.allclose(values, [want])
    if angle < 1.0:
        assert np.allclose(np.abs(axes[0, 0]), [1.0, 0.0, 0.0])


def test_two_parallel_walls_and_a_floor_leave_one_direction_open() -> None:
    """Planes with normals y and z say nothing about x. The step skips that direction, so the
    pose keeps its initial value there and reaches the truth in the others."""
    target, source = _planes(1, "yz"), moved(inverse(TRUE), _planes(2, "yz"))
    start = se3_exp((0.2, 0.0, 0.0), (0.0, 0.0, 0.0))
    settings = Settings(residual="point_to_plane", min_information=0.002)
    got = align(source, Surface(source, 20).normals, Surface(target, 20), start, settings)
    assert [it.rank for it in got.history] == [5] * len(got.history)
    difference = np.subtract(got.pose.t, TRUE.t)
    assert abs(difference[1]) < 1e-3 and abs(difference[2]) < 1e-3
    assert abs(got.pose.t[0] - 0.2) < 0.02


def test_the_cauchy_loss_bounds_wrong_pairs() -> None:
    """A tenth of the source lies on an object that stands 0.4 m in front of a wall and that
    the target does not contain."""
    target, clean = _planes(1), _planes(2)
    clean[:150, 0] -= 0.4
    source = moved(inverse(TRUE), clean)
    plain = _run("point_to_plane", target, source)
    robust = _run("point_to_plane", target, source, threshold=1.0)
    assert _error(plain) > 0.02
    assert _error(robust) < 0.1 * _error(plain)
    assert robust.history[-1].cost < plain.history[-1].cost


def test_too_few_pairs_leave_the_pose() -> None:
    far = _planes(2) + 100.0
    got = _run("gicp", _planes(1), far)
    assert got.pose == STILL and got.history == ()


def test_the_published_defaults_and_their_ranges() -> None:
    params = _params()
    assert params.section == "registration"
    assert params.get_string("residual") == "gicp" and params.get_int("neighbors") == 20
    assert params.scenarios == ["hall01_lidar_loop", "corridor04_lidar_degenerate"]
    bad: list[tuple[str, str | float]] = [
        ("residual", "ndt"), ("sigma", 0.0), ("neighbors", 2), ("d_max", 0.0),
    ]
    for name, value in bad:
        with pytest.raises(ParamError):
            params.set(name, value)


def test_what_the_estimator_needs() -> None:
    needed = Gicp(_params()).required_capabilities()
    assert needed == {Capability.LIDAR}
    with pytest.raises(ValueError, match="gicp needs lidar"):
        check_capabilities("gicp", needed, {Capability.IMU})


def test_the_first_steps_of_the_hall(episodes: dict[str, Episode]) -> None:
    """Pinned to the double, as in the C++ test of the same name."""
    episode = _first(episodes["hall01_lidar_loop"], 31)
    got = {
        residual: evaluate(Gicp(_params(residual=residual)).run(episode, None), episode)
        for residual in ("point_to_point", "point_to_plane", "gicp")
    }
    rpe = {residual: m["rpe_rmse"] for residual, m in got.items()}
    assert rpe["gicp"] < rpe["point_to_plane"] < rpe["point_to_point"]
    assert got["gicp"]["ate_rmse"] == 0.03681796738953271
    assert rpe["gicp"] == 0.004567080530112738


def test_the_corridor_keeps_the_motion_along_its_axis(episodes: dict[str, Episode]) -> None:
    """Between the ends the scan does not fix the motion along the corridor. Solving for it
    anyway takes the estimate away from the truth."""
    episode = _first(episodes["corridor04_lidar_degenerate"], 61)
    kept, solved = (
        evaluate(Gicp(_params(stride=16, min_information=m)).run(episode, None), episode)
        for m in (0.002, 0.0)
    )
    assert kept["ate_rmse"] < 0.5 * solved["ate_rmse"]


def test_the_trace_holds_both_poses(episodes: dict[str, Episode]) -> None:
    episode = _first(episodes["hall01_lidar_loop"], 3)
    buffer = io.StringIO()
    result = Gicp(_params()).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    names = [e["event"] for e in events]
    assert names == ["step_observed", "pose_estimated", "pose3_estimated"] * 3
    assert episode.start is not None
    # No scan ends at step 0, so the estimate there is the given start pose.
    assert events[2]["pose3"][:3] == list(episode.start.pose.t)
    for event, pose in zip(events[1::3], result.poses, strict=True):
        assert event["pose"] == [pose.x, pose.y, pose.theta]
