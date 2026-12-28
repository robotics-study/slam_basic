"""visual_geometry.perspective_n_point, core.reprojection and core.similarity."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core import similarity as sim
from slam.core.camera import back_project, project
from slam.core.linalg import null_space
from slam.core.reprojection import predict_pixel, reprojection_residual
from slam.core.rng import Rng
from slam.core.types import CameraConfig, Point, Pose3, Vec3
from slam.visual_geometry import perspective_n_point as pnp

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=1.0, baseline=0.12,
)  # fmt: skip
POSE = Pose3(se3.so3_exp((0.2, -0.3, 0.1)), (0.4, -0.2, 0.3))


def _scene(rng: Rng, count: int, plane: bool = False) -> list[Vec3]:
    """World points in front of POSE."""
    out: list[Vec3] = []
    for _ in range(count):
        x, y = 3.0 * rng.uniform01() - 1.5, 2.0 * rng.uniform01() - 1.0
        z = 4.0 + 0.3 * x if plane else 2.5 + 3.0 * rng.uniform01()
        out.append(se3.act(POSE, (x, y, z)))
    return out


def _pixels(points: list[Vec3], sigma: float, rng: Rng, pose: Pose3 = POSE) -> list[Point]:
    out: list[Point] = []
    for p in points:
        u, v = project(CAMERA, se3.act_inverse(pose, p))
        u += rng.gaussian(0.0, sigma)
        out.append((u, v + rng.gaussian(0.0, sigma)))
    return out


def _rays(pixels: list[Point]) -> list[Point]:
    return [back_project(CAMERA, u, v)[:2] for u, v in pixels]


def _difference(a: Pose3, b: Pose3) -> tuple[float, float]:
    """(rad, m)."""
    turn = se3.so3_log(se3.multiply(se3.transpose(a.r), b.r))
    return math.dist(turn, (0, 0, 0)), math.dist(a.t, b.t)


def test_real_roots() -> None:
    assert pnp.real_roots([0.0, 2.0, -4.0]) == [2.0]
    assert pnp.real_roots([5.0]) == []
    assert pnp.real_roots([1.0, 0.0, 1.0]) == []
    assert pnp.real_roots([1.0, -2.0, 1.0]) == [1.0]  # touches zero without crossing it
    found = pnp.real_roots([1.0, -10.0, 35.0, -50.0, 24.0])
    assert found == pytest.approx([1.0, 2.0, 3.0, 4.0], abs=1e-12)


def test_null_space_is_orthonormal_and_ordered() -> None:
    rng = np.random.default_rng(0)
    a = rng.normal(size=(20, 6))
    basis = np.array(null_space(a.tolist(), 3))
    assert basis @ basis.T == pytest.approx(np.eye(3), abs=1e-12)
    sizes = np.linalg.norm(a @ basis.T, axis=0)
    assert sizes == pytest.approx(np.linalg.svd(a, compute_uv=False)[::-1][:3], rel=1e-12)


def test_p3p_contains_the_true_pose_and_every_pose_explains_the_image() -> None:
    rng = Rng(1)
    counts: set[int] = set()
    for _ in range(300):
        points = _scene(rng, 3)
        rays = _rays(_pixels(points, 0.0, rng))
        poses = pnp.p3p(points, rays)
        counts.add(len(poses))
        assert min(sum(_difference(p, POSE)) for p in poses) < 1e-6
        for pose in poses:
            for x, ray in zip(points, rays, strict=True):
                p = se3.act_inverse(pose, x)
                assert p[2] > 0.0
                assert (p[0] / p[2], p[1] / p[2]) == pytest.approx(ray, abs=1e-9)
    assert max(counts) <= 4
    assert len(counts) > 1


def _equilateral(height: float) -> tuple[list[Vec3], list[Point]]:
    """A triangle of side sqrt(3) seen from a point above its center."""
    half = 0.5 * math.sqrt(3.0)
    points: list[Vec3] = [(1.0, 0.0, height), (-0.5, half, height), (-0.5, -half, height)]
    return points, [(x / z, y / z) for x, y, z in points]


def test_p3p_of_the_symmetric_example_has_four_solutions() -> None:
    # Fischler & Bolles, 1981: numerator and denominator of u vanish together at v = 1.
    points, rays = _equilateral(math.sqrt(3.0))
    found = pnp.distances(pnp.triangle(points, rays))
    assert len(found) == 4
    assert sorted(round(min(s) / max(s), 9) for s in found) == [0.25, 0.25, 0.25, 1.0]
    assert min(sum(_difference(p, Pose3(se3.IDENTITY, (0.0, 0.0, 0.0))))
               for p in pnp.p3p(points, rays)) < 1e-9


def test_p3p_rejects_collinear_points() -> None:
    points = [(0.0, 0.0, 2.0), (1.0, 0.0, 2.0), (2.0, 0.0, 2.0)]
    assert pnp.p3p(points, [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)]) == []


def test_law_of_cosines_is_singular_on_the_danger_cylinder() -> None:
    """The determinant of the three equations vanishes on the cylinder through the points
    with its axis along their normal, and nowhere else on this line of sight."""
    def determinant(x: float) -> float:
        points = [(1.0, 0.0, 0.0), (-0.5, 0.75**0.5, 0.0), (-0.5, -(0.75**0.5), 0.0)]
        s = [math.dist(p, (x, 0.3, 1.7)) for p in points]
        cosines = [
            (s[i] ** 2 + s[j] ** 2 - 3.0) / (2.0 * s[i] * s[j]) for i, j in ((1, 2), (0, 2), (0, 1))
        ]
        ca, cb, cg = cosines
        a, b = s[1] - s[2] * ca, s[2] - s[1] * ca
        c, e = s[0] - s[2] * cb, s[2] - s[0] * cb
        g, h = s[0] - s[1] * cg, s[1] - s[0] * cg
        return a * e * g + b * c * h

    on = math.sqrt(1.0 - 0.09)
    assert abs(determinant(on)) < 1e-12
    assert determinant(0.9 * on) * determinant(1.1 * on) < 0.0


@pytest.mark.parametrize("plane", [False, True])
def test_epnp_is_exact_without_noise(plane: bool) -> None:
    rng = Rng(2)
    for count in (5, 6, 20) if not plane else (6, 20):
        points = _scene(rng, count, plane)
        control = pnp.control_points(points)
        assert len(control.points) == (3 if plane else 4)
        for p, w in zip(points, control.weights, strict=True):
            assert sum(w) == pytest.approx(1.0, abs=1e-12)
            back = np.array(w) @ np.array(control.points)
            assert back == pytest.approx(np.array(p), abs=1e-3 if plane else 1e-12)
        pose = pnp.epnp(points, _rays(_pixels(points, 0.0, rng)))
        assert pose is not None
        assert max(_difference(pose, POSE)) < 1e-6
    with pytest.raises(ValueError, match="at least 5"):
        pnp.epnp(points[:4], [(0.0, 0.0)] * 4)


def test_refinement_improves_epnp_and_matches_its_covariance() -> None:
    rng = Rng(3)
    points = _scene(rng, 30)
    linear, refined = [], []
    for _ in range(60):
        pixels = _pixels(points, 1.0, rng)
        start = pnp.epnp(points, _rays(pixels))
        assert start is not None
        linear.append(_difference(start, POSE)[1])
        pose = pnp.refine_pose(CAMERA, points, pixels, start)
        rho, phi = se3.se3_log(se3.compose(se3.inverse(POSE), pose))
        refined.append([*rho, *phi])
    errors = np.array(refined)
    assert np.sqrt(np.mean(errors[:, :3] ** 2) * 3) < np.sqrt(np.mean(np.square(linear)))
    covariance = pnp.pose_covariance(CAMERA, points, POSE, 1.0)
    assert covariance is not None
    ratio = errors.std(axis=0) / np.sqrt(np.diag(np.array(covariance)))
    assert ratio == pytest.approx(np.ones(6), abs=0.3)


def test_covariance_needs_three_points() -> None:
    points = _scene(Rng(4), 2)
    assert pnp.pose_covariance(CAMERA, points, POSE, 1.0) is None


def test_estimate_pose_rejects_wrong_matches() -> None:
    rng = Rng(5)
    points = _scene(rng, 60)
    pixels = _pixels(points, 1.0, rng)
    for i in range(20):
        pixels[i] = (640.0 * rng.uniform01(), 480.0 * rng.uniform01())
    found = pnp.estimate_pose(CAMERA, points, pixels, 4.0, rng)
    assert found is not None
    assert len([i for i in found.inliers if i < 20]) <= 1
    assert len(found.inliers) >= 38
    assert _difference(found.refined, POSE)[1] < 0.02


def test_estimate_pose_gives_up() -> None:
    rng = Rng(6)
    points = _scene(rng, 12)
    pixels = [(640.0 * rng.uniform01(), 480.0 * rng.uniform01()) for _ in points]
    assert pnp.estimate_pose(CAMERA, points, pixels, 0.01, rng, max_trials=20) is None
    assert pnp.pixel_error(CAMERA, POSE, se3.act(POSE, (0.0, 0.0, -1.0)), (0.0, 0.0)) == math.inf


@pytest.mark.parametrize("stereo", [False, True])
def test_reprojection_jacobians(stereo: bool) -> None:
    point = se3.act(POSE, (0.4, -0.3, 2.5))
    pixel = [300.0, 200.0, 280.0] if stereo else [300.0, 200.0]
    residual = reprojection_residual(0, 1, CAMERA, pixel, 2.0)
    pose_value = [*POSE.r, *POSE.t]
    e, (by_pose, by_point) = residual.evaluate([pose_value, [*point]])
    assert residual.information[0][0] == 0.25
    assert len(e) == len(pixel)
    h = 1e-6
    for k in range(6):
        xi = [h if i == k else 0.0 for i in range(6)]
        moved = se3.compose(POSE, se3.se3_exp((xi[0], xi[1], xi[2]), (xi[3], xi[4], xi[5])))
        ahead = residual.evaluate([[*moved.r, *moved.t], [*point]])[0]
        for r in range(len(e)):
            assert (ahead[r] - e[r]) / h == pytest.approx(by_pose[r][k], abs=2e-2)
    for k in range(3):
        shifted = [x + (h if i == k else 0.0) for i, x in enumerate(point)]
        ahead = residual.evaluate([pose_value, shifted])[0]
        for r in range(len(e)):
            assert (ahead[r] - e[r]) / h == pytest.approx(by_point[r][k], abs=2e-2)


def test_predicted_disparity() -> None:
    u, _, right = predict_pixel(CAMERA, (0.0, 0.0, 2.1), True)
    assert u - right == pytest.approx(24.0)


def test_align_points() -> None:
    rng = Rng(7)
    source = _scene(rng, 10)
    truth = sim.Similarity3(1.7, POSE.r, POSE.t)
    target = [sim.act(truth, p) for p in source]
    found = sim.align_points(source, target, True)
    assert found.s == pytest.approx(1.7, rel=1e-12)
    assert max(_difference(sim.rigid(found), POSE)) < 1e-12
    assert sim.align_points(source, target, False).s == 1.0
    assert sim.align_points([(1.0, 1.0, 1.0)] * 3, source[:3], True).s == 1.0
