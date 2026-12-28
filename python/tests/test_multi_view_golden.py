"""The doubles that python/ and cpp/ must share for perspective_n_point and
bundle_adjustment. cpp/tests/test_multi_view.cpp repeats the computation.
"""

from slam.core import se3
from slam.core.camera import back_project, disparity, project
from slam.core.rng import Rng
from slam.core.similarity import align_points
from slam.core.types import CameraConfig, Point, Pose3, Vec3
from slam.visual_geometry import bundle_adjustment as ba
from slam.visual_geometry import perspective_n_point as pnp

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=1.0, baseline=0.12,
)  # fmt: skip
POSE = Pose3(se3.so3_exp((0.2, -0.3, 0.1)), (0.4, -0.2, 0.3))

GOLDEN: dict[str, list[object]] = {
    "P3P": [
        2,
        "0x1.49f1b636df904p-1",
        "-0x1.4ae3e3377a0b7p-2",
        "0x1.6eac1b287e038p-2",
        "0x1.eccd23b4165dcp-1",
        "0x1.6ea3f94e09756p-1",
        "0x1.33c9deadd3e4cp+2",
    ],
    "EPNP": [
        "0x1.a59e8461f7a64p-2",
        "-0x1.8e5a2beead68cp-3",
        "0x1.3546d14fcc590p-2",
        "-0x1.0095b0bbc318dp-3",
        "-0x1.29681a19310a3p-16",
        "0x1.604b3a68a29f0p-19",
        "0x1.637076d357a14p-1",
        "0x1.6cbd3ab2cac5ep+1",
    ],
    "RANSAC": [
        "0x1.7fc7da20e4d16p-2",
        "-0x1.ae5bf596d4b7ep-3",
        "0x1.4434f0e391e70p-2",
        "0x1.9edc1e3585304p-2",
        "-0x1.9f0028b374821p-3",
        "0x1.3249870cfb00cp-2",
        "-0x1.af19f54294134p-3",
        30,
        10,
    ],
    "BUNDLE": [
        "converged",
        12,
        "0x1.9ba9952df252fp+7",
        1611,
        "0x1.14517e7e40131p+0",
        "0x1.88488e45b2194p-4",
        "0x1.ca3727608a133p-7",
        "0x1.ae0b17ea5f81fp+0",
        "-0x1.3f238d49d13d1p-1",
        "0x1.7f55442d823adp+1",
    ],
    "REDUCED": [
        "0x1.146eb803aab40p+18",
        "0x1.81b8e6e726999p+14",
        "-0x1.602b8b74d9e08p+12",
        "-0x1.6ea34fff0af85p-3",
        "0x1.d6f80dedfe6d4p-3",
    ],
}


def _check(name: str, *values: object) -> None:
    assert [v.hex() if isinstance(v, float) else v for v in values] == GOLDEN[name]


def scene() -> tuple[list[Vec3], list[Point]]:
    """40 points seen from POSE with pixel noise, the first 10 matched wrongly."""
    rng = Rng(21)
    points: list[Vec3] = []
    pixels: list[Point] = []
    for _ in range(40):
        x = 3.0 * rng.uniform01() - 1.5
        y = 2.0 * rng.uniform01() - 1.0
        p = (x, y, 2.5 + 3.0 * rng.uniform01())
        points.append(se3.act(POSE, p))
        u, v = project(CAMERA, p)
        u += rng.gaussian(0.0, 1.0)
        pixels.append((u, v + rng.gaussian(0.0, 1.0)))
    for k in range(10):
        u = 640.0 * rng.uniform01()
        pixels[k] = (u, 480.0 * rng.uniform01())
    return points, pixels


def test_perspective_n_point() -> None:
    points, pixels = scene()
    rays: list[Point] = []
    for u, v in pixels:
        x, y, _ = back_project(CAMERA, u, v)
        rays.append((x, y))
    poses = pnp.p3p(points[10:13], rays[10:13])
    _check("P3P", len(poses), *(poses[0].t), *(poses[-1].t))
    linear = pnp.epnp(points[10:], rays[10:])
    assert linear is not None
    covariance = pnp.pose_covariance(CAMERA, points[10:], linear, 1.0)
    assert covariance is not None
    fit = align_points(points[:6], points[6:12], True)
    _check("EPNP", *linear.t, linear.r[1], covariance[0][4], covariance[5][5], fit.s, fit.t[2])
    found = pnp.estimate_pose(CAMERA, points, pixels, 3.0, Rng(22))
    assert found is not None
    _check(
        "RANSAC", *found.minimal.t, *found.refined.t, found.refined.r[5], len(found.inliers),
        len(found.trials),
    )  # fmt: skip


def bundle() -> tuple[ba.Bundle, list[ba.Observation]]:
    """Four cameras moving sideways, stereo in the last two, started from wrong values."""
    rng = Rng(23)
    truth = [
        Pose3(se3.so3_exp((0.0, -0.1 * i, 0.02 * i)), (0.35 * i, 0.03 * i, 0.0)) for i in range(4)
    ]
    points: list[Vec3] = []
    for _ in range(24):
        x = 3.0 * rng.uniform01() - 1.0
        y = 2.0 * rng.uniform01() - 1.0
        points.append((x, y, 2.5 + 2.0 * rng.uniform01()))
    observations: list[ba.Observation] = []
    for i in range(4):
        for j in range(24):
            p = se3.act_inverse(truth[i], points[j])
            u, v = project(CAMERA, p)
            pixel = [u, v] if i < 2 else [u, v, u - disparity(CAMERA, p[2])]
            observations.append(
                ba.Observation(i, j, tuple(a + rng.gaussian(0.0, 1.0) for a in pixel))
            )
    o = observations[30]
    observations[30] = ba.Observation(o.pose, o.point, (o.pixel[0] + 40.0, o.pixel[1]))
    poses = [truth[0]]
    for p in truth[1:]:
        d = [rng.gaussian(0.0, 0.03) for _ in range(6)]
        poses.append(se3.compose(p, se3.se3_exp((d[0], d[1], d[2]), (d[3], d[4], d[5]))))
    moved: list[Vec3] = []
    for x, y, z in points:
        dx = rng.gaussian(0.0, 0.1)
        dy = rng.gaussian(0.0, 0.1)
        moved.append((x + dx, y + dy, z + rng.gaussian(0.0, 0.1)))
    return ba.Bundle(poses, moved), observations


def test_bundle_adjustment() -> None:
    start, observations = bundle()
    found = ba.bundle_adjust(CAMERA, start, observations, huber=2.0)
    last = found.result.history[-1]
    _check(
        "BUNDLE", found.result.status, len(found.result.history), last.cost, last.nnz,
        *found.bundle.poses[3].t, *found.bundle.points[23],
    )  # fmt: skip
    system = ba.normal_equations(CAMERA, start, observations)
    reduced = ba.reduced_system(system, 4)
    gauge = ba.gauge_directions(start)
    _check(
        "REDUCED", reduced.s[0][0], reduced.s[3][16], reduced.rhs[7], gauge[4][2][0],
        gauge[6][9][1],
    )  # fmt: skip
