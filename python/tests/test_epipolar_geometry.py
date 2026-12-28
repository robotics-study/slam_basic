"""visual_geometry.epipolar_geometry and visual_geometry.triangulation."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.camera import back_project, project
from slam.core.linalg import svd
from slam.core.rng import Rng
from slam.core.types import CameraConfig, Point, Pose3, Vec3
from slam.visual_geometry import epipolar_geometry as eg
from slam.visual_geometry import triangulation as tri
from slam.visual_geometry.dlt import homography, transfer

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=0.5,
)  # fmt: skip
MOTION = Pose3(se3.so3_exp((0.05, -0.2, 0.04)), (-0.6, 0.1, 0.2))
LENGTH = math.sqrt(0.41)


def _scene(rng: Rng, count: int, plane: bool = False) -> list[Vec3]:
    out: list[Vec3] = []
    for _ in range(count):
        x, y = 3.0 * rng.uniform01() - 1.5, 2.0 * rng.uniform01() - 1.0
        out.append((x, y, 4.0 + 0.3 * x if plane else 2.5 + 3.0 * rng.uniform01()))
    return out


def _views(
    points: list[Vec3], motion: Pose3, sigma: float, rng: Rng
) -> tuple[list[Point], list[Point]]:
    """Normalized image points with pixel noise."""
    views: tuple[list[Point], list[Point]] = ([], [])
    for x in points:
        for out, p in zip(views, (x, se3.act(motion, x)), strict=True):
            u, v = project(CAMERA, p)
            a, b, _ = back_project(CAMERA, u + rng.gaussian(0, sigma), v + rng.gaussian(0, sigma))
            out.append((a, b))
    return views


def _errors(pose: Pose3, truth: Pose3) -> tuple[float, float]:
    """Degrees of rotation and of the direction of translation."""
    turn = se3.so3_log(se3.multiply(se3.transpose(pose.r), truth.r))
    n = math.sqrt(sum(x * x for x in truth.t))
    cosine = sum(a * b for a, b in zip(pose.t, truth.t, strict=True)) / n
    return math.degrees(math.hypot(*turn)), math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def test_constraint_and_lines() -> None:
    e = eg.essential_from_pose(MOTION)
    p, q = _views(_scene(Rng(1), 20), MOTION, 0.0, Rng(1))
    for a, b in zip(p, q, strict=True):
        line = eg.epipolar_line(e, a)
        assert line[0] * b[0] + line[1] * b[1] + line[2] == pytest.approx(0.0, abs=1e-14)
        assert eg.sampson_distance(e, a, b) == pytest.approx(0.0, abs=1e-14)
    # Every epipolar line passes through the epipole, the image of the other center.
    epipole = MOTION.t
    assert np.dot(eg.epipolar_line(e, p[0]), epipole) == pytest.approx(0.0, abs=1e-14)
    assert eg.sampson_distance((0.0,) * 9, p[0], q[0]) == 0.0


def test_essential_example_of_the_page() -> None:
    """Pure sideways motion: E = [t]_x, and matches share their row."""
    e = eg.essential_from_pose(Pose3(se3.IDENTITY, (-1.0, 0.0, 0.0)))
    assert e == (0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0)
    line = eg.epipolar_line(e, (0.2, 0.1))
    assert line == (0.0, 1.0, -0.1)
    assert svd([[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]).s == [1.0, 1.0, 0.0]


def test_sampson_distance_is_first_order_exact() -> None:
    """Against the distance to the nearest exact pair, found by projecting onto the
    constraint repeatedly."""
    e = eg.essential_from_pose(MOTION)
    x = np.array([0.1, 0.05, 0.31, -0.02])
    start = x.copy()
    m = np.array(e).reshape(3, 3)
    for _ in range(50):
        a, b = np.array([x[0], x[1], 1]), np.array([x[2], x[3], 1])
        grad = np.concatenate([(m.T @ b)[:2], (m @ a)[:2]])
        value = b @ m @ a + grad @ (start - x)
        x = start - grad * value / (grad @ grad)
    exact = np.linalg.norm(x - start)
    d = eg.sampson_distance(e, (start[0], start[1]), (start[2], start[3]))
    assert abs(d) == pytest.approx(exact, rel=0.02)


def test_eight_exact_points_give_the_essential_matrix() -> None:
    p, q = _views(_scene(Rng(2), 8), MOTION, 0.0, Rng(1))
    found = np.array(eg.essential_matrix(p, q))
    truth = np.array(eg.essential_from_pose(MOTION)) / LENGTH
    sign = math.copysign(1.0, float(found @ truth))
    assert sign * found == pytest.approx(truth, abs=1e-10)
    # In pixels the same algorithm gives F = K^-T E K^-1.
    pix = [[(420 * x + 320, 420 * y + 240) for x, y in side] for side in (p, q)]
    f = np.array(eg.fundamental_matrix(*pix)).reshape(3, 3)
    assert np.linalg.svd(f, compute_uv=False)[2] < 1e-12
    for a, b in zip(*pix, strict=True):
        assert np.array([*b, 1]) @ f @ np.array([*a, 1]) == pytest.approx(0.0, abs=1e-9)


def test_four_poses_and_the_choice() -> None:
    for seed in range(6):
        rng = Rng(seed)
        motion = se3.se3_exp(
            (rng.gaussian(0, 0.4), rng.gaussian(0, 0.4), rng.gaussian(0, 0.4)),
            (rng.gaussian(0, 0.1), rng.gaussian(0, 0.1), rng.gaussian(0, 0.1)),
        )
        p, q = _views(_scene(rng, 12), motion, 0.0, rng)
        e = eg.essential_from_pose(motion)
        poses = eg.decompose(e)
        for pose in poses:
            assert se3.multiply(pose.r, se3.transpose(pose.r)) == pytest.approx(
                se3.IDENTITY, abs=1e-14
            )
            back = np.array(eg.essential_from_pose(pose))
            unit = np.array(e) / np.linalg.norm(motion.t)
            assert min(np.abs(back - unit).max(), np.abs(back + unit).max()) < 1e-13
        counts = eg.points_in_front(poses, p, q)
        assert sorted(counts) == [0, 0, 0, 12]
        assert max(_errors(poses[counts.index(12)], motion)) < 1e-5


def test_normalization_matters_in_pixels() -> None:
    """Mean distance to the epipolar line, with and without the normalizing transforms, for
    points that cover a part of the image away from its corner."""
    with_it, without = [], []

    def aside(points: list[Vec3]) -> list[Vec3]:
        return [(0.5 * x + 0.4 * z, 0.5 * y + 0.3 * z, z) for x, y, z in points]

    for seed in range(20):
        rng = Rng(seed)
        p, q = _views(aside(_scene(rng, 20)), MOTION, 0.5, rng)
        a, b = ([(420 * x + 320, 420 * y + 240) for x, y in side] for side in (p, q))
        plain = svd(eg.constraint_rows(a, b)).v
        raw = np.array([row[-1] for row in plain]).reshape(3, 3)
        u, s, vt = np.linalg.svd(raw)
        raw = u @ np.diag([s[0], s[1], 0]) @ vt
        good = np.array(eg.fundamental_matrix(a, b))
        clean_p, clean_q = _views(aside(_scene(Rng(100 + seed), 30)), MOTION, 0.0, rng)
        for out, f in ((with_it, good), (without, raw.ravel())):
            out.append(np.mean([
                abs(eg.sampson_distance(tuple(f), (420 * x + 320, 420 * y + 240),
                                        (420 * u + 320, 420 * v + 240)))
                for (x, y), (u, v) in zip(clean_p, clean_q, strict=True)
            ]))
        raw_s, s9 = svd(eg.constraint_rows(a, b)).s, eg.constraint_singular_values(a, b)
        assert raw_s[0] / raw_s[7] > 1e4 and s9[0] / s9[7] < 100
    assert np.median(without) > 5.0 * np.median(with_it)


def test_degenerate_scenes_leave_a_three_dimensional_null_space() -> None:
    rng = Rng(3)
    general = eg.constraint_singular_values(*_views(_scene(rng, 30), MOTION, 0.0, rng))
    assert general[7] > 1e-3 and general[8] < 1e-13
    plane = eg.constraint_singular_values(*_views(_scene(rng, 30, plane=True), MOTION, 0.0, rng))
    turn = Pose3(MOTION.r, (0.0, 0.0, 0.0))
    turned = eg.constraint_singular_values(*_views(_scene(rng, 30), turn, 0.0, rng))
    for s in (plane, turned):
        assert s[5] > 1e-3 and s[6] < 1e-13
    # Both are described by a homography instead.
    for motion, flat in ((MOTION, True), (turn, False)):
        p, q = _views(_scene(rng, 30, plane=flat), motion, 0.0, rng)
        h = homography(p, q)
        for a, b in zip(p, q, strict=True):
            assert transfer(h, a) == pytest.approx(b, abs=1e-12)


def test_refinement_jacobian_and_gain() -> None:
    linear, refined = [], []
    for seed in range(15):
        rng = Rng(seed)
        p, q = _views(_scene(rng, 40), MOTION, 0.5, rng)
        e = eg.essential_matrix(p, q)
        poses = eg.decompose(e)
        counts = eg.points_in_front(poses, p, q)
        start = poses[counts.index(max(counts))]
        end = eg.refine_pose(start, p, q)

        def cost(pose: Pose3, p: list[Point] = p, q: list[Point] = q) -> float:
            e = eg.essential_from_pose(pose)
            return sum(eg.sampson_distance(e, a, b) ** 2 for a, b in zip(p, q, strict=True))

        assert cost(end) <= cost(start)
        assert math.sqrt(sum(x * x for x in end.t)) == pytest.approx(1.0, abs=1e-15)
        linear.append(_errors(start, MOTION)[1])
        refined.append(_errors(end, MOTION)[1])
    assert np.mean(refined) < 0.7 * np.mean(linear)
    h, value = 1e-6, [*MOTION.r, *(x / LENGTH for x in MOTION.t)]
    residual = eg._sampson_residual((0.1, 0.05), (0.3, -0.02))
    e0, (j,) = residual.evaluate([value])
    for k in range(5):
        d = [h if i == k else 0.0 for i in range(5)]
        hi = residual.evaluate([eg._retract(value, d)])[0][0]
        lo = residual.evaluate([eg._retract(value, [-x for x in d])])[0][0]
        assert (hi - lo) / (2 * h) == pytest.approx(j[0][k], abs=1e-8)
    assert e0[0] != 0.0
    # At the epipoles the distance has no direction to grow in.
    straight = eg._sampson_residual((0.0, 0.0), (0.0, 0.0))
    assert straight.evaluate([[*se3.IDENTITY, 0.0, 0.0, 1.0]]) == ([0.0], [[[0.0] * 5]])


def test_relative_pose_with_outliers() -> None:
    rng = Rng(4)
    p, q = _views(_scene(rng, 80), MOTION, 0.5, rng)
    for i in range(24):
        q[i] = (1.4 * rng.uniform01() - 0.7, 1.0 * rng.uniform01() - 0.5)
    found = eg.estimate_relative_pose(p, q, 1.5 / 420, rng)
    assert found is not None
    assert sum(i >= 24 for i in found.inliers) >= 50
    assert sorted(found.in_front)[:3] == [0, 0, 0] and max(found.in_front) >= 40
    assert max(_errors(found.refined, MOTION)) < 3.0
    assert eg.estimate_relative_pose(p[:7], q[:7], 1e-3, rng) is None


# --- triangulation ---


def test_two_exact_rays_meet() -> None:
    cameras = [Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), se3.inverse(MOTION)]
    for x in _scene(Rng(6), 10):
        pts = [(c[0] / c[2], c[1] / c[2]) for c in (x, se3.act(MOTION, x))]
        found = tri.triangulate(cameras, pts)
        assert found == pytest.approx(x, abs=1e-12)
        rho = tri.inverse_depth(MOTION, pts[0], pts[1])
        assert rho == pytest.approx(1.0 / x[2], abs=1e-13)
    # Two parallel rays: x = 1/4 seen from both ends of a sideways baseline.
    side = [cameras[0], Pose3(se3.IDENTITY, (1.0, 0.0, 0.0))]
    assert tri.triangulate(side, [(0.25, 0.0), (0.25, 0.0)]) is None


def test_triangulation_example_of_the_page() -> None:
    """Cameras 1 m apart, images 0.25 and -0.25: the point is 2 m ahead, midway."""
    side = [Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), Pose3(se3.IDENTITY, (1.0, 0.0, 0.0))]
    assert tri.triangulate(side, [(0.25, 0.0), (-0.25, 0.0)]) == pytest.approx((0.5, 0, 2))
    assert tri.inverse_depth(se3.inverse(side[1]), (0.25, 0.0), (-0.25, 0.0)) == 0.5


def _pair(baseline: float) -> list[Pose3]:
    return [
        Pose3(se3.IDENTITY, (-0.5 * baseline, 0.0, 0.0)),
        Pose3(se3.IDENTITY, (0.5 * baseline, 0.0, 0.0)),
    ]


def test_depth_deviation_grows_with_the_square_of_depth() -> None:
    for depth in (2.0, 4.0, 8.0):
        cov = tri.point_covariance(_pair(0.4), CAMERA, 0.5, (0.0, 0.0, depth))
        assert cov is not None
        closed = tri.depth_std(depth, 0.4, 420.0, 0.5)
        # The point lies on the middle axis, so the first-order depth error is the
        # disparity error alone.
        assert math.sqrt(cov[2][2]) == pytest.approx(closed, rel=1e-9)
        assert tri.inverse_depth_std(0.4, 420.0, 0.5) == pytest.approx(closed / depth**2)
    assert tri.point_covariance(_pair(0.0), CAMERA, 0.5, (0.0, 0.0, 4.0)) is None
    assert tri.parallax(*_pair(2.0), (0.0, 0.0, 1.0)) == pytest.approx(math.pi / 2)


def test_refinement_and_covariance_against_samples() -> None:
    cameras = [Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), se3.inverse(MOTION)]
    x, rng = (0.4, -0.2, 4.0), Rng(8)
    exact = [project(CAMERA, se3.act_inverse(c, x)) for c in cameras]
    predicted = tri.point_covariance(cameras, CAMERA, 0.5, x)
    assert predicted is not None
    errors = []
    for _ in range(500):
        pixels = [(u + rng.gaussian(0, 0.5), v + rng.gaussian(0, 0.5)) for u, v in exact]
        rays = [back_project(CAMERA, u, v)[:2] for u, v in pixels]
        start = tri.triangulate(cameras, rays)
        assert start is not None
        best = tri.refine(cameras, CAMERA, pixels, start)
        assert tri.reprojection_error(cameras, CAMERA, pixels, best) <= (
            tri.reprojection_error(cameras, CAMERA, pixels, start) + 1e-9
        )
        errors.append(np.subtract(best, x))
    e = np.array(errors)
    whitened = np.linalg.solve(np.linalg.cholesky(np.array(predicted)), e.T)
    assert whitened @ whitened.T / len(e) == pytest.approx(np.eye(3), abs=0.2)


def test_inverse_depth_interval() -> None:
    near, far = tri.depth_interval(0.5, 0.05, 2.0)
    assert (near, far) == pytest.approx((1 / 0.6, 1 / 0.4))
    assert tri.depth_interval(0.1, 0.05, 2.0)[1] == math.inf
    assert tri.depth_interval(-0.2, 0.05, 2.0) == (math.inf, math.inf)


def test_depth_signs() -> None:
    p, q = (0.25, 0.0), (-0.25, 0.0)
    motion = Pose3(se3.IDENTITY, (-1.0, 0.0, 0.0))
    assert tri.in_front_of_both(motion, p, q)
    assert not tri.in_front_of_both(motion, q, p)
    # The point at the epipole of a forward motion has no observable depth.
    forward = Pose3(se3.IDENTITY, (0.0, 0.0, -1.0))
    assert tri.inverse_depth(forward, (0.0, 0.0), (0.0, 0.0)) is None
    assert not tri.in_front_of_both(forward, (0.0, 0.0), (0.0, 0.0))
    # In front of the first camera, behind the second one that moved past it.
    assert not tri.in_front_of_both(Pose3(se3.IDENTITY, (0.0, 0.0, -3.0)), (0.5, 0.0), (-1.0, 0.0))
