"""visual_geometry.bundle_adjustment."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.camera import disparity, project
from slam.core.least_squares import Options, cholesky, factorize, optimize, solve_cholesky
from slam.core.rng import Rng
from slam.core.similarity import act, align_points
from slam.core.types import CameraConfig, Pose3, Vec3
from slam.visual_geometry import bundle_adjustment as ba

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=1.0, baseline=0.12,
)  # fmt: skip


def _scene(
    cameras: int, points: int, sigma: float, seed: int, stereo: bool = False
) -> tuple[ba.Bundle, list[ba.Observation]]:
    """Cameras moving sideways past a cloud of points, each seeing what is in its image."""
    rng = Rng(seed)
    poses = [
        Pose3(se3.so3_exp((0.0, -0.1 * i, 0.02 * i)), (0.35 * i, 0.03 * i, 0.0))
        for i in range(cameras)
    ]
    cloud: list[Vec3] = [
        (4.0 * rng.uniform01() - 1.5, 2.0 * rng.uniform01() - 1.0, 2.5 + 2.0 * rng.uniform01())
        for _ in range(points)
    ]
    observations: list[ba.Observation] = []
    for i, pose in enumerate(poses):
        for j, x in enumerate(cloud):
            p = se3.act_inverse(pose, x)
            u, v = project(CAMERA, p)
            if p[2] < 0.2 or not (0.0 <= u < 640.0 and 0.0 <= v < 480.0):
                continue
            pixel = [u, v, u - disparity(CAMERA, p[2])] if stereo else [u, v]
            observations.append(
                ba.Observation(i, j, tuple(a + rng.gaussian(0.0, sigma) for a in pixel))
            )
    return ba.Bundle(poses, cloud), observations


def _seen_twice(
    scene: tuple[ba.Bundle, list[ba.Observation]],
) -> tuple[ba.Bundle, list[ba.Observation]]:
    bundle, observations = scene
    often = [
        j for j in range(len(bundle.points)) if sum(o.point == j for o in observations) >= 2
    ]
    kept = [ba.Observation(o.pose, often.index(o.point), o.pixel) for o in observations
            if o.point in often]
    return ba.Bundle(bundle.poses, [bundle.points[j] for j in often]), kept


def _disturbed(truth: ba.Bundle, rng: Rng, fixed: int = 1) -> ba.Bundle:
    def noise(s: float) -> Vec3:
        return (rng.gaussian(0.0, s), rng.gaussian(0.0, s), rng.gaussian(0.0, s))

    poses = [
        p if i < fixed else se3.compose(p, se3.se3_exp(noise(0.05), noise(0.02)))
        for i, p in enumerate(truth.poses)
    ]
    points: list[Vec3] = []
    for x in truth.points:
        d = noise(0.1)
        points.append((x[0] + d[0], x[1] + d[1], x[2] + d[2]))
    return ba.Bundle(poses, points)


def test_recovers_the_scene_up_to_scale() -> None:
    truth, observations = _seen_twice(_scene(4, 40, 0.0, 1))
    found = ba.bundle_adjust(CAMERA, _disturbed(truth, Rng(2)), observations)
    assert found.result.status == "converged"
    assert found.result.history[-1].cost < 1e-9
    fit = align_points(found.bundle.points, truth.points, True)
    assert abs(fit.s - 1.0) > 1e-4  # only the first pose is held, so the scale is free
    for j in sorted({o.point for o in observations}):
        assert math.dist(act(fit, found.bundle.points[j]), truth.points[j]) < 1e-4


def test_stereo_observations_fix_the_scale() -> None:
    truth, observations = _scene(4, 30, 0.0, 1, stereo=True)
    truth = ba.Bundle(truth.poses, [*truth.points, (0.0, 0.0, -5.0)])  # behind every camera
    start = _disturbed(truth, Rng(2))
    found = ba.bundle_adjust(CAMERA, start, observations)
    seen = {o.point for o in observations}
    assert 0 < len(seen) < 31
    for j, x in enumerate(found.bundle.points):
        if j in seen:
            assert math.dist(x, truth.points[j]) < 1e-6
        else:
            assert x == start.points[j]


@pytest.mark.parametrize("stereo", [False, True])
def test_gauge_directions_change_no_image(stereo: bool) -> None:
    truth, observations = _seen_twice(_scene(3, 20, 0.0, 3, stereo))
    system = ba.normal_equations(CAMERA, truth, observations, fixed_poses=())
    h = np.array(system.dense()[0])
    directions = np.array([[x for block in d for x in block] for d in ba.gauge_directions(truth)])
    curvature = np.einsum("ki,ij,kj->k", directions, h, directions)
    assert curvature[:6] == pytest.approx(np.zeros(6), abs=1e-6)
    assert (curvature[6] > 1.0) == stereo
    small = np.sum(np.linalg.eigvalsh(h) < 1e-6)
    assert small == (6 if stereo else 7)


def test_reduced_system_gives_the_step_of_the_full_one() -> None:
    truth, observations = _seen_twice(_scene(4, 40, 1.0, 4, stereo=True))
    system = ba.normal_equations(CAMERA, truth, observations)
    reduced = ba.reduced_system(system, 4)
    assert reduced.poses == [1, 2, 3]
    factor = factorize(system, ba.points_first(4, system.free))
    assert factor is not None
    step = factor.solve([[-x for x in block] for block in system.b])
    low = cholesky(reduced.s)
    assert low is not None
    small = solve_cholesky(low, [-x for x in reduced.rhs])
    assert small == pytest.approx([x for v in (1, 2, 3) for x in step[v]], rel=1e-9, abs=1e-12)
    h, b = system.dense()
    full = np.linalg.solve(np.array(h), -np.array(b))
    assert full[:18] == pytest.approx(np.array(small), rel=1e-8, abs=1e-12)


def test_points_first_leaves_a_smaller_factor() -> None:
    truth, observations = _scene(5, 40, 1.0, 5, stereo=True)
    system = ba.normal_equations(CAMERA, truth, observations)
    good = factorize(system, ba.points_first(5, system.free))
    bad = factorize(system, system.free)
    assert good is not None and bad is not None
    assert good.nnz < 0.4 * bad.nnz


def test_sparse_and_dense_steps_agree() -> None:
    truth, observations = _scene(3, 10, 1.0, 6, stereo=True)
    start = _disturbed(truth, Rng(7))
    variables, residuals = ba._problem(CAMERA, start, observations, (0,), 1.0)
    a = optimize(variables, residuals, Options(linear="dense", max_iterations=5))
    b = optimize(variables, residuals, Options(max_iterations=5))
    assert [it.cost for it in a.history] == pytest.approx([it.cost for it in b.history], rel=1e-9)


def test_huber_limits_a_wrong_match() -> None:
    truth, observations = _scene(4, 30, 0.5, 8, stereo=True)
    o = observations[40]
    observations[40] = ba.Observation(o.pose, o.point, (o.pixel[0] + 80.0, *o.pixel[1:]))
    start = _disturbed(truth, Rng(9))

    def error(huber: float | None) -> float:
        found = ba.bundle_adjust(CAMERA, start, observations, huber=huber)
        pairs = zip(found.bundle.poses, truth.poses, strict=True)
        return max(math.dist(a.t, b.t) for a, b in pairs)

    assert error(2.0) < 0.5 * error(None)


def test_fixed_poses_stay() -> None:
    truth, observations = _scene(4, 30, 1.0, 10)
    start = _disturbed(truth, Rng(11), fixed=2)
    found = ba.bundle_adjust(CAMERA, start, observations, fixed_poses={0, 1})
    assert found.bundle.poses[:2] == truth.poses[:2]
    assert found.bundle.poses[2] != start.poses[2]
