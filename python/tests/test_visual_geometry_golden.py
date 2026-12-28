"""The doubles that python/ and cpp/ must share: one computation through every function of
foundations.lie_groups and visual_geometry. cpp/tests/test_visual_geometry.cpp repeats it.
"""

from slam.core import se3
from slam.core.camera import back_project, pose_jacobian, project
from slam.core.rng import Rng
from slam.core.types import CameraConfig, Point, Pose3, Vec3
from slam.foundations.lie_groups import (
    UncertainPose,
    angle_between,
    geodesic,
    inverted,
    repeat,
)
from slam.visual_geometry import camera_model as cm
from slam.visual_geometry import epipolar_geometry as eg
from slam.visual_geometry import triangulation as tri
from slam.visual_geometry.line_fitting import ransac_line, wall_scan

CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=0.5,
)  # fmt: skip
MOTION = Pose3(se3.so3_exp((0.05, -0.2, 0.04)), (-0.6, 0.1, 0.2))

GOLDEN: dict[str, list[object]] = {
    "LIE": [
        "-0x1.98323394d2c56p-7",
        "0x1.c9db49d653dccp-3",
        "0x1.0b5a6d9f0d3e6p-4",
        "-0x1.3cf386f913733p+1",
        "-0x1.0a8b08f31d34bp-2",
        "0x1.6eb54f875794dp+1",
    ],
    "LINE": [
        "-0x1.1815c077be3b9p-2",
        "0x1.ec79b95748e4ap-1",
        "0x1.a4cee1c48da04p-1",
        20,
        11,
        [27, 28],
    ],
    "LENS": [
        "0x1.3ecc2d6f09205p-2",
        "-0x1.a8f6df91ebac2p-3",
        "0x1.0000000000000p+0",
    ],
    "CAL": [
        "0x1.a0ccf81239c28p+8",
        "0x1.de88c75be1e1ap+7",
        "-0x1.0527602dbe829p-2",
        "0x1.1243735f17d4dp-2",
        "0x1.ffbe58538bddcp+1",
        "0x1.7cb442d5bd3fbp+8",
        "0x1.fc72b3a729771p-1",
        14,
    ],
    "EPI": [
        "-0x1.e500590e8e178p-1",
        "-0x1.de6c6be663701p-1",
        "0x1.48f68a2b10d96p-2",
        "-0x1.97c9936701edep-3",
        "0x1.094feb8e01b13p+1",
        29,
        548,
        (0, 22, 0, 0),
    ],
    "TRI": [
        "0x1.14652f2534fbep+2",
        "0x1.1465c189c4a9dp+2",
        "0x1.d989abae1942ep-9",
        "-0x1.686cc4b7651b8p-16",
        "0x1.2b2dadc4b3143p-2",
        "0x1.e4cf24d83eb1bp-4",
        "0x1.da2e01aa7c644p-3",
    ],
    "JAC": [
        "-0x1.9333333333333p+3",
        "0x1.9333333333334p+3",
    ],
}


def _check(name: str, *values: object) -> None:
    assert [v.hex() if isinstance(v, float) else v for v in values] == GOLDEN[name]


def test_lie_groups() -> None:
    covariance = [[0.01 if i == j else 0.001 for j in range(6)] for i in range(6)]
    a = UncertainPose(se3.from_degrees((1.0, 2.0, 0.5, 10.0, -20.0, 60.0)), covariance)
    b = repeat(a.mean, a, 3)[-1]
    _check(
        "LIE", b.covariance[0][4], b.covariance[2][2], inverted(b).covariance[1][3], b.mean.t[0],
        geodesic(a.mean.r, b.mean.r, 0.3)[1], angle_between(a.mean.r, b.mean.r),
    )  # fmt: skip


def test_line() -> None:
    rng = Rng(5)
    points = wall_scan((0.5, 1.0), (7.5, 3.0), 30, 12, 0.03, ((0.0, 0.0), (8.0, 6.0)), rng)
    found = ransac_line(points, 0.09, rng)
    assert found is not None
    line, search = found
    last = search.trials[-1].sample
    _check("LINE", *line, len(search.inliers), len(search.trials), list(last))


def test_camera_model() -> None:
    back = cm.undistort(cm.Distortion(-0.25, 0.06, 0.001, -0.002), 0.3, -0.2)
    assert back is not None
    _check("LENS", *back, cm.radius_limit(cm.Distortion(-0.5, 0.1)))
    k, lens = cm.Intrinsics(420.0, 415.0, 325.0, 238.0), cm.Distortion(-0.25, 0.06)
    corners, rng = cm.board_corners(6, 5, 0.1), Rng(3)
    boards = [
        se3.from_degrees((0.05, 0.0, 1.0, 25.0, 0.0, 0.0)),
        se3.from_degrees((-0.1, 0.05, 1.1, 0.0, 30.0, 5.0)),
        se3.from_degrees((0.0, -0.1, 1.0, -30.0, 10.0, 0.0)),
    ]
    views = [cm.observe_board(k, lens, board, corners, 0.3, rng) for board in boards]
    c = cm.calibrate(corners, views)
    assert c is not None
    _check(
        "CAL", c.intrinsics.fx, c.intrinsics.cy, c.distortion.k1, c.rms, c.sigma[0],
        c.closed_form.fx, c.boards[2].t[2], c.iterations,
    )  # fmt: skip
    j = pose_jacobian(CAMERA, (0.4, -0.3, 2.0))
    _check("JAC", j[0][3], j[1][4])


def _noisy(p: Vec3, rng: Rng) -> Point:
    u, v = project(CAMERA, p)
    u += rng.gaussian(0.0, 0.5)
    x, y, _ = back_project(CAMERA, u, v + rng.gaussian(0.0, 0.5))
    return (x, y)


def test_two_views() -> None:
    rng = Rng(4)
    p: list[Point] = []
    q: list[Point] = []
    for _ in range(40):
        x = 3.0 * rng.uniform01() - 1.5
        y = 2.0 * rng.uniform01() - 1.0
        point = (x, y, 2.5 + 3.0 * rng.uniform01())
        p.append(_noisy(point, rng))
        q.append(_noisy(se3.act(MOTION, point), rng))
    for k in range(12):
        x = 1.4 * rng.uniform01() - 0.7
        q[k] = (x, rng.uniform01() - 0.5)
    found = eg.estimate_relative_pose(p, q, 1.5 / 420.0, rng)
    assert found is not None
    _check(
        "EPI", found.linear.t[0], found.refined.t[0], found.refined.t[2], found.refined.r[2],
        eg.constraint_singular_values(p, q)[8], len(found.inliers), len(found.trials),
        found.in_front,
    )  # fmt: skip

    cameras = [Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), se3.inverse(MOTION)]
    start = tri.triangulate(cameras, [p[20], q[20]])
    assert start is not None
    pixels = [(420.0 * x + 320.0, 420.0 * y + 240.0) for x, y in (p[20], q[20])]
    best = tri.refine(cameras, CAMERA, pixels, start)
    covariance = tri.point_covariance(cameras, CAMERA, 0.5, best)
    assert covariance is not None
    _check(
        "TRI", start[2], best[2], covariance[2][2], covariance[0][1],
        tri.reprojection_error(cameras, CAMERA, pixels, best),
        tri.parallax(cameras[0], cameras[1], best), tri.inverse_depth(MOTION, p[20], q[20]),
    )  # fmt: skip
