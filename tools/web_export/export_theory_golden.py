"""Reference values of the theory pages for the browser parity check.

Theory pages have no estimator and therefore no trace. Their TypeScript modules are
compared with the numbers that this script computes with the Python implementation
(document/scripts/check-engine-parity.mjs). Each entry holds the inputs and the output,
so the check repeats exactly this computation.

Usage: PYTHONPATH=$PWD/python python tools/web_export/export_theory_golden.py
"""

from __future__ import annotations

import json
from collections.abc import Iterable
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

from slam.core import se3
from slam.core.bag_of_words import bow_vector, idf, train_vocabulary
from slam.core.camera import back_project, pose_jacobian, project
from slam.core.factors import diagonal, pose_information
from slam.core.geometry import pose_compose
from slam.core.least_squares import Options, Result
from slam.core.lidar import Lidar
from slam.core.matching import match
from slam.core.metrics import align, aligned_ate_rmse, nees, nees_bounds, relative_error
from slam.core.pose_gaussian import PoseEstimate, correct, innovation
from slam.core.preintegration import imu_factor, predict, preintegrate
from slam.core.ransac import Trial
from slam.core.render import Light, corresponding_pixel, render
from slam.core.reprojection import predict_pixel
from slam.core.rng import Rng
from slam.core.se3 import from_rpy, multiply
from slam.core.sim import build_episode
from slam.core.strapdown import ImuBias, ImuNoise, NavState, align_at_rest
from slam.core.trajectory import Spline
from slam.core.types import (
    CameraConfig,
    ImuSample,
    Point,
    Pose,
    Pose3,
    Step,
    Twist,
    Vec3,
    Vec6,
)
from slam.demos.demo_common import episode_of
from slam.features import data_association as da
from slam.foundations import lie_groups as lie
from slam.foundations.motion_models import (
    Velocity,
    Wheels,
    calibrate,
    odometry_covariance,
    odometry_density,
    sample_odometry,
    sample_velocity,
    square_path,
    velocity_covariance,
    velocity_density,
)
from slam.foundations.nonlinear_least_squares import (
    bearing_cost,
    localize_from_bearings,
)
from slam.foundations.range_models import (
    BeamModel,
    FieldModel,
    beam_log_likelihood,
    distance_field,
    expected_range,
    field_log_likelihood,
    fit_beam_model,
    sample_range,
    scan_correlation,
)
from slam.foundations.slam_problem import dead_reckoning
from slam.graph_based import sliding_window as sw
from slam.graph_based import variable_ordering as vo
from slam.inertial import imu_model as im
from slam.inertial import imu_preintegration as ip
from slam.lidar_odometry import motion_distortion as distortion
from slam.maps.loader import load_map, load_scenario
from slam.place_recognition import appearance_based as ab
from slam.place_recognition.fab_map import (
    Detector,
    FabMap,
    chow_liu,
    independent_words,
    strongest_neighborhood,
)
from slam.visual_geometry import bundle_adjustment as ba
from slam.visual_geometry import camera_model as cm
from slam.visual_geometry import corner_detection as cd
from slam.visual_geometry import epipolar_geometry as eg
from slam.visual_geometry import feature_matching as fm
from slam.visual_geometry import orb
from slam.visual_geometry import perspective_n_point as pnp
from slam.visual_geometry import triangulation as tri
from slam.visual_geometry.line_fitting import fit_line, ransac_line, wall_scan

OUT = Path(__file__).resolve().parents[2] / "document" / "scripts" / "theory-golden.json"

LANDMARKS = [(3.0, 7.0), (9.0, 7.0), (3.0, 2.0), (9.0, 2.0)]
BEARINGS = [1.05, 0.302, -1.015, -0.312]
SIGMA = 0.03
# Steps below this change the cost by less than its rounding error, so whether LM accepts
# them depends on the last bit of atan2, which JavaScript does not share with libm.
STEP_TOLERANCE = 1e-5
ODOMETRY = [Twist(0.5, 0.1, 0.3), Twist(0.6, 0.0, -0.8), Twist(0.4, -0.2, 2.9)] * 4


def _result(result: Result) -> dict[str, object]:
    return {
        "status": result.status,
        "state": result.state,
        "trialCost": [it.trial_cost for it in result.history],
        "lam": [it.lam for it in result.history],
        "accepted": [it.accepted for it in result.history],
        "nnz": [it.nnz for it in result.history],
    }


def nonlinear_least_squares() -> dict[str, object]:
    runs: list[dict[str, object]] = []
    # Iterates that run away to infinity amplify the last bit, so Gauss-Newton is compared
    # from a start inside its region of convergence.
    for start, options in [
        ((11.0, 1.0), Options(step_tolerance=STEP_TOLERANCE)),
        (
            (11.0, 1.0),
            Options(step_tolerance=STEP_TOLERANCE, damping="identity", lambda_init=100.0),
        ),
        ((6.0, 4.5), Options(method="gn", step_tolerance=STEP_TOLERANCE)),
        (
            (6.0, 4.5),
            Options(method="gn", linear="dense", step_tolerance=STEP_TOLERANCE),
        ),
    ]:
        runs.append(
            {
                "start": start,
                "options": {
                    "method": options.method,
                    "linear": options.linear,
                    "stepTolerance": options.step_tolerance,
                    "damping": options.damping,
                    "lambdaInit": options.lambda_init,
                },
                "cost": bearing_cost(start, LANDMARKS, BEARINGS, SIGMA),
                "result": _result(
                    localize_from_bearings(LANDMARKS, BEARINGS, SIGMA, start, options)
                ),
            }
        )
    return {"landmarks": LANDMARKS, "bearings": BEARINGS, "sigma": SIGMA, "runs": runs}


def slam_problem() -> dict[str, object]:
    path = dead_reckoning(Pose(1.0, 2.0, 0.4), ODOMETRY, 0.05, 0.035)
    return {
        "start": [1.0, 2.0, 0.4],
        "odometry": [[u.dx, u.dy, u.dtheta] for u in ODOMETRY],
        "sigmaXy": 0.05,
        "sigmaTheta": 0.035,
        "poses": [[p.pose.x, p.pose.y, p.pose.theta] for p in path],
        "covariances": [p.covariance for p in path],
    }


def _pose(p: Pose) -> list[float]:
    return [p.x, p.y, p.theta]


def motion_models() -> dict[str, object]:
    start, seed = Pose(1.0, 2.0, 0.4), 7
    velocity = Velocity(1.0, 0.8, 1.5)
    alpha_v = [0.02, 0.01, 0.03, 0.05, 0.01, 0.01]
    # The second motion drives in reverse.
    motions = [Twist(1.2, 0.5, 0.7), Twist(-0.8, 0.1, -0.2)]
    alpha_o = [0.05, 0.01, 0.01, 0.02]
    actual, believed, side = Wheels(0.998, 1.002, 0.41), Wheels(1.0, 1.0, 0.4), 4.0
    rng = Rng(seed)
    by_velocity = [sample_velocity(start, velocity, alpha_v, rng) for _ in range(4)]
    by_odometry = [[sample_odometry(start, m, alpha_o, rng) for _ in range(4)] for m in motions]
    paths = [square_path(actual, believed, side, clockwise) for clockwise in (True, False)]
    cw, ccw = [(path[-1].x, path[-1].y) for path in paths]
    found = calibrate(believed, side, cw, ccw)
    return {
        "input": {
            "start": _pose(start),
            "seed": seed,
            "velocity": vars(velocity),
            "alphaV": alpha_v,
            "motions": [[m.dx, m.dy, m.dtheta] for m in motions],
            "alphaO": alpha_o,
            "actual": vars(actual),
            "believed": vars(believed),
            "side": side,
        },
        "output": {
            "velocity": {
                "samples": [_pose(p) for p in by_velocity],
                "densities": [velocity_density(p, start, velocity, alpha_v) for p in by_velocity],
                "covariance": velocity_covariance(velocity, alpha_v),
            },
            "odometry": [
                {
                    "samples": [_pose(p) for p in samples],
                    "densities": [odometry_density(p, start, m, alpha_o) for p in samples],
                    "covariance": odometry_covariance(m, alpha_o),
                }
                for m, samples in zip(motions, by_odometry, strict=True)
            ],
            "squares": [[_pose(p) for p in path] for path in paths],
            "wheels": vars(found),
        },
    }


def _camel(model: BeamModel | FieldModel) -> dict[str, float]:
    return {("rMax" if key == "r_max" else key): value for key, value in vars(model).items()}


def range_models() -> dict[str, object]:
    grid = load_map(OUT.parents[2] / "maps" / "grid" / "office01.yaml")
    model = BeamModel(0.8, 0.1, 0.05, 0.05, sigma=0.3, rate=0.5, r_max=6.0)
    field_model = FieldModel(hit=0.9, random=0.1, sigma=0.2, r_max=6.0)
    seed = 5
    rng = Rng(seed)
    expected = [1.5 + 0.1 * k for k in range(40)]
    readings = [(sample_range(e, model, rng), e) for e in expected]
    start = BeamModel(0.25, 0.25, 0.25, 0.25, sigma=1.0, rate=1.0, r_max=6.0)
    poses = [Pose(4.6, 4.4, 0.1), Pose(4.7, 4.2, 0.2), Pose(9.1, 2.6, -1.0)]
    bearings = [-3.0 + 0.25 * k for k in range(24)]
    scan = [(b, min(expected_range(grid, poses[0], b, 6.0) + 0.04, 6.0)) for b in bearings]
    field = distance_field(grid)
    return {
        "input": {
            "model": _camel(model), "field": _camel(field_model), "seed": seed,
            "expected": expected, "start": _camel(start), "scan": scan,
            "poses": [_pose(p) for p in poses],
        },
        "output": {
            "readings": readings,
            "fits": [
                {"model": _camel(f.model), "logLikelihood": f.log_likelihood}
                for f in fit_beam_model(readings, start, 6)
            ],
            "distances": field[9],
            "beam": [beam_log_likelihood(grid, p, scan, model) for p in poses],
            "likelihoodField": [
                field_log_likelihood(grid, field, p, scan, field_model) for p in poses
            ],
            "correlation": [scan_correlation(grid, p, scan, 6.0) for p in poses],
        },
    }  # fmt: skip


def trajectory_evaluation() -> dict[str, object]:
    truth = [Pose(1.0, 2.0, 0.3)]
    for u in ODOMETRY:
        truth.append(pose_compose(truth[-1], u))
    rng = Rng(4)
    estimate = [
        Pose(0.6 * p.y + rng.gaussian(0.0, 0.1), -0.6 * p.x + rng.gaussian(0.0, 0.1), p.theta)
        for p in truth
    ]
    # The end of a dead-reckoned drive, corrected by one known landmark.
    drift = dead_reckoning(truth[0], ODOMETRY, 0.05, 0.03)[-1]
    seen = [innovation(drift.pose, (4.0, 3.0), 2.5, 0.4)]
    after = correct(drift, seen, [0.01, 0.0009])
    return {
        "input": {
            "truth": [_pose(p) for p in truth], "estimate": [_pose(p) for p in estimate],
            "moves": [[u.dx, u.dy, u.dtheta] for u in ODOMETRY],
        },
        "output": {
            "rigid": vars(align(estimate, truth)),
            "similarity": vars(align(estimate, truth, with_scale=True)),
            "ate": [aligned_ate_rmse(estimate, truth, scale) for scale in (False, True)],
            "relative": [vars(relative_error(estimate, truth, d)) for d in (0.5, 2.0)],
            "corrected": {"pose": _pose(after.pose), "covariance": after.covariance},
            "nees": nees([0.02, -0.01, 0.03], after.covariance),
            "bounds": nees_bounds(3, 50),
        },
    }  # fmt: skip


def _pose3(p: Pose3) -> dict[str, object]:
    return {"r": p.r, "t": p.t}


def _trial(t: Trial) -> dict[str, object]:
    return {"sample": t.sample, "support": t.support, "best": t.best, "needed": t.needed}


def lie_groups() -> dict[str, object]:
    pose: Vec6 = (1.0, 2.0, 0.5, 10.0, -20.0, 60.0)
    covariance = [[0.01 if i == j else 0.001 for j in range(6)] for i in range(6)]
    start: Vec3 = (0.2, -0.3, 0.1)
    end: Vec3 = (1.4, 1.2, 2.0)
    fractions = [0.0, 0.25, 0.6, 1.0]
    step = lie.UncertainPose(se3.from_degrees(pose), covariance)
    last = lie.repeat(step.mean, step, 2)[2]
    a, b = se3.from_rpy(*start), se3.from_rpy(*end)
    xi = lie.error(step.mean, last.mean)
    rho: Vec3 = (xi[0], xi[1], xi[2])
    phi: Vec3 = (xi[3], xi[4], xi[5])
    return {
        "input": {
            "pose": pose, "covariance": covariance, "count": 2, "from": start, "to": end,
            "fractions": fractions,
        },
        "output": {
            "covariance": last.covariance,
            "inverted": lie.inverted(last).covariance,
            "xi": xi,
            "distance": lie.squared_distance(xi, last.covariance),
            "planar": lie.planar(last.covariance),
            "geodesic": [lie.geodesic(a, b, s) for s in fractions],
            "euler": [lie.euler_interpolation(start, end, s) for s in fractions],
            "angle": lie.angle_between(a, b),
            "jacobian": se3.se3_left_jacobian(rho, phi),
            "jacobianInverse": se3.se3_left_jacobian_inverse(rho, phi),
            "between": _pose3(se3.interpolate(step.mean, last.mean, 0.3)),
        },
    }  # fmt: skip


CAMERA = CameraConfig(
    width=640, height=480, fx=420.0, fy=420.0, cx=320.0, cy=240.0, depth_min=0.2, depth_max=8.0,
    sigma_pixel=0.5,
)  # fmt: skip
CAMERA_JSON = {
    "width": 640, "height": 480, "fx": 420.0, "fy": 420.0, "cx": 320.0, "cy": 240.0,
    "depth_min": 0.2, "depth_max": 8.0, "sigma_pixel": 0.5,
}  # fmt: skip


def camera_model() -> dict[str, object]:
    k, lens = cm.Intrinsics(420.0, 415.0, 325.0, 238.0), cm.Distortion(-0.25, 0.02)
    boards: list[Vec6] = [
        (0.05, 0.0, 1.0, 25.0, 0.0, 0.0),
        (-0.1, 0.05, 1.1, 0.0, 30.0, 5.0),
        (0.0, -0.1, 1.0, -30.0, 10.0, 0.0),
    ]
    corners, rng = cm.board_corners(6, 5, 0.1), Rng(3)
    views = [cm.observe_board(k, lens, se3.from_degrees(b), corners, 0.3, rng) for b in boards]
    found = cm.calibrate(corners, views)
    if found is None:
        raise RuntimeError("the golden calibration has no solution")
    points = [(0.3, -0.2), (0.0, 0.0), (3.0, 2.0)]
    return {
        "input": {
            "intrinsics": vars(k), "lens": vars(lens), "size": [6, 5], "square": 0.1,
            "boards": boards, "sigma": 0.3, "seed": 3, "points": points, "camera": CAMERA_JSON,
        },
        "output": {
            "views": views,
            # The number of iterations depends on the last bits at convergence.
            "found": {
                "intrinsics": vars(found.intrinsics),
                "distortion": vars(found.distortion),
                "boards": [_pose3(b) for b in found.boards],
                "rms": found.rms,
                "sigma": found.sigma,
                "closedForm": vars(found.closed_form),
            },
            "undistorted": [cm.undistort(lens, x, y) for x, y in points],
            "limit": cm.radius_limit(lens),
            "jacobian": pose_jacobian(CAMERA, (0.4, -0.3, 2.0)),
        },
    }  # fmt: skip


def ransac() -> dict[str, object]:
    start, end, box = (0.5, 1.0), (7.5, 3.0), ((0.0, 0.0), (8.0, 6.0))
    rng = Rng(5)
    points = wall_scan(start, end, 30, 12, 0.03, box, rng)
    found = ransac_line(points, 0.09, rng)
    if found is None:
        raise RuntimeError("the golden scan has no line")
    line, search = found
    return {
        "input": {
            "start": start, "end": end, "count": 30, "outliers": 12, "sigma": 0.03, "box": box,
            "threshold": 0.09, "seed": 5,
        },
        "output": {
            "points": points, "line": line, "all": fit_line(points), "inliers": search.inliers,
            "trials": [_trial(t) for t in search.trials],
        },
    }  # fmt: skip


MOTION = Pose3(se3.so3_exp((0.05, -0.2, 0.04)), (-0.6, 0.1, 0.2))


def _two_views() -> tuple[list[Point], list[Point]]:
    """40 pairs with pixel noise, the first 12 of them wrong."""
    rng = Rng(4)
    views: tuple[list[Point], list[Point]] = ([], [])
    for _ in range(40):
        x = 3.0 * rng.uniform01() - 1.5
        y = 2.0 * rng.uniform01() - 1.0
        point = (x, y, 2.5 + 3.0 * rng.uniform01())
        for out, p in zip(views, (point, se3.act(MOTION, point)), strict=True):
            u, v = project(CAMERA, p)
            u += rng.gaussian(0.0, 0.5)
            a, b, _ = back_project(CAMERA, u, v + rng.gaussian(0.0, 0.5))
            out.append((a, b))
    for k in range(12):
        x = 1.4 * rng.uniform01() - 0.7
        views[1][k] = (x, rng.uniform01() - 0.5)
    return views


def epipolar_geometry() -> dict[str, object]:
    p, q = _two_views()
    found = eg.estimate_relative_pose(p, q, 1.5 / 420.0, Rng(9))
    if found is None:
        raise RuntimeError("the golden pair has no relative pose")
    return {
        "input": {"p": p, "q": q, "threshold": 1.5 / 420.0, "seed": 9},
        "output": {
            "linear": _pose3(found.linear), "refined": _pose3(found.refined),
            "inliers": found.inliers, "inFront": found.in_front, "trials": len(found.trials),
            "singularValues": eg.constraint_singular_values(p, q),
        },
    }  # fmt: skip


def triangulation() -> dict[str, object]:
    p, q = (side[20] for side in _two_views())
    pixels = [(420.0 * x + 320.0, 420.0 * y + 240.0) for x, y in (p, q)]
    cameras = [Pose3(se3.IDENTITY, (0.0, 0.0, 0.0)), se3.inverse(MOTION)]
    linear = tri.triangulate(cameras, [p, q])
    if linear is None:
        raise RuntimeError("the golden rays are parallel")
    refined = tri.refine(cameras, CAMERA, pixels, linear)
    return {
        "input": {
            "motion": _pose3(MOTION), "camera": CAMERA_JSON, "p": p, "q": q, "pixels": pixels,
            "sigma": 0.5,
        },
        "output": {
            "linear": linear, "refined": refined,
            "covariance": tri.point_covariance(cameras, CAMERA, 0.5, refined),
            "error": tri.reprojection_error(cameras, CAMERA, pixels, refined),
            "parallax": tri.parallax(cameras[0], cameras[1], refined),
            "inverseDepth": tri.inverse_depth(MOTION, p, q),
            "depthStd": tri.depth_std(4.0, 0.3, CAMERA.fx, 0.5),
            "interval": tri.depth_interval(0.5, 0.05, 2.0),
        },
    }  # fmt: skip


def perspective_n_point() -> dict[str, object]:
    """30 points in front of a camera, the first 8 matched wrongly."""
    rng, pose = Rng(31), se3.inverse(MOTION)
    points: list[Vec3] = []
    pixels: list[Point] = []
    for k in range(30):
        x = 3.0 * rng.uniform01() - 1.5
        y = 2.0 * rng.uniform01() - 1.0
        p = (x, y, 2.5 + 3.0 * rng.uniform01())
        points.append(se3.act(pose, p))
        u, v = project(CAMERA, p)
        u += rng.gaussian(0.0, 1.0)
        v += rng.gaussian(0.0, 1.0)
        pixels.append((v, u) if k < 8 else (u, v))
    rays = [back_project(CAMERA, u, v)[:2] for u, v in pixels]
    linear = pnp.epnp(points[8:], rays[8:])
    planar = [(x, y, 4.0) for x, y, _ in points[8:16]]
    seen = [se3.act_inverse(pose, p) for p in planar]
    flat = pnp.epnp(planar, [(p[0] / p[2], p[1] / p[2]) for p in seen])
    found = pnp.estimate_pose(CAMERA, points, pixels, 3.0, Rng(32))
    if linear is None or flat is None or found is None:
        raise RuntimeError("the golden points do not determine a pose")
    return {
        "input": {"camera": CAMERA_JSON, "points": points, "pixels": pixels, "pose": _pose3(pose)},
        "output": {
            "minimal": [_pose3(p) for p in pnp.p3p(points[8:11], rays[8:11])],
            "linear": _pose3(linear), "flat": _pose3(flat), "ransac": _pose3(found.minimal),
            "refined": _pose3(found.refined), "inliers": found.inliers,
            "trials": len(found.trials),
            "covariance": pnp.pose_covariance(CAMERA, points[8:], linear, 1.0),
        },
    }  # fmt: skip


def bundle_adjustment() -> dict[str, object]:
    """Three stereo cameras and 15 points started from disturbed values, one match wrong."""
    rng = Rng(33)
    camera = replace(CAMERA, baseline=0.12)
    truth = [Pose3(se3.so3_exp((0.0, -0.1 * i, 0.0)), (0.35 * i, 0.0, 0.0)) for i in range(3)]
    points: list[Vec3] = []
    for _ in range(15):
        x = 2.0 * rng.uniform01() - 0.6
        y = 2.0 * rng.uniform01() - 1.0
        points.append((x, y, 2.5 + 2.0 * rng.uniform01()))
    observations: list[ba.Observation] = []
    for i, pose in enumerate(truth):
        for j, x3 in enumerate(points):
            clean = predict_pixel(camera, se3.act_inverse(pose, x3), i > 0)
            pixel = tuple(a + rng.gaussian(0.0, 1.0) for a in clean)
            observations.append(ba.Observation(i, j, pixel))
    observations[20] = ba.Observation(1, 5, (100.0, 100.0))
    start = ba.Bundle(
        [Pose3(p.r, (1.1 * p.t[0], 0.02, 0.05)) if i else p for i, p in enumerate(truth)],
        [(x + 0.05, y, 1.1 * z) for x, y, z in points],
    )
    found = ba.bundle_adjust(camera, start, observations, huber=2.0)
    reduced = ba.reduced_system(ba.normal_equations(camera, start, observations), 3)
    return {
        "input": {
            "camera": {**CAMERA_JSON, "baseline": 0.12}, "huber": 2.0,
            "start": {"poses": [_pose3(p) for p in start.poses], "points": start.points},
            "observations": [vars(o) for o in observations],
        },
        "output": {
            "poses": [_pose3(p) for p in found.bundle.poses], "points": found.bundle.points,
            "costs": [it.cost for it in found.result.history], "status": found.result.status,
            "nnz": found.result.history[-1].nnz, "reduced": vars(reduced),
            "gauge": ba.gauge_directions(start),
        },
    }  # fmt: skip


def variable_ordering() -> dict[str, object]:
    # A robot that sweeps a floor in lanes, with a loop closure to the previous lane.
    side = 7
    at = [side * r + (side - 1 - c if r % 2 else c) for r in range(side) for c in range(side)]
    count = side * side
    links = [(k, k + 1) for k in range(count - 1)]
    links += [(a, b) for a, b in zip(at, at[side:], strict=False) if b - a > 1]
    positions = [(0.0, 0.0)] * count
    for k, v in enumerate(at):
        positions[v] = (float(k % side), float(k // side))
    dims = [3 if k % 5 else 2 for k in range(count)]
    orders = [
        list(range(count)),
        vo.minimum_degree(count, links),
        vo.nested_dissection(links, positions),
    ]
    eliminations = [vo.eliminate(count, links, order) for order in orders]
    costs = [vo.cost(e, order, dims) for e, order in zip(eliminations, orders, strict=True)]
    return {
        "input": {"links": links, "positions": positions, "dims": dims},
        "output": {
            "orders": orders,
            "eliminations": [{"fill": e.fill, "columns": e.columns} for e in eliminations],
            "costs": [{"nnz": c.nnz, "operations": c.operations} for c in costs],
        },
    }  # fmt: skip


def sliding_window() -> dict[str, object]:
    sc = load_scenario(OUT.parents[2] / "maps" / "scenarios" / "loop01_ring.yaml")
    steps = build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks, sc.sigma_xy,
        sc.sigma_theta, sc.seed,
    ).steps[:20]  # fmt: skip
    first = steps[0].gt
    start = Pose(first.x, first.y, first.theta + 0.2)
    prior = diagonal(1e4, 1e4, 25.0)
    motion, sensor = pose_information(0.05, 0.035), diagonal(400.0, 1.0 / 0.03**2)
    runs = {}
    strategies: tuple[sw.Strategy, ...] = ("fixed", "marginalized", "first_estimates")
    for strategy in strategies:
        smoother = sw.SlidingWindow(sw.Settings(4, strategy, start, prior, motion, sensor))
        frames = [smoother.update(step) for step in steps]
        runs[strategy] = [
            {
                "poses": [_pose(p) for p in f.poses], "covariance": f.covariance,
                "landmarks": [[i, list(p)] for i, p in f.landmarks.items()],
                "iterations": f.iterations,
            }
            for f in frames
        ]  # fmt: skip
    return {
        "input": {
            "window": 4, "start": _pose(start), "prior": prior, "motion": motion, "sensor": sensor,
            "steps": [
                {
                    "odom": None if s.odom is None else [s.odom.dx, s.odom.dy, s.odom.dtheta],
                    "obs": [
                        {"id": z.id, "bearing": z.bearing, "range": z.range} for z in s.obs or ()
                    ],
                }
                for s in steps
            ],
        },
        "output": runs,
    }  # fmt: skip


def data_association() -> dict[str, object]:
    """Two drives of office01_unknown_ids with strong heading noise, and the search of one step."""
    scenario = load_scenario(OUT.parents[2] / "maps" / "scenarios" / "office01_unknown_ids.yaml")
    steps, landmarks = [], tuple(scenario.landmarks or ())
    for seed in (7, 42):
        episode = build_episode(
            scenario.grid, list(scenario.waypoints), scenario.step_meters, scenario.sensor, landmarks,
            0.05, 0.14, seed,
        )  # fmt: skip
        steps.append(episode.steps)
    q = diagonal(0.05**2, 0.05**2, 0.14**2)
    r = [0.05**2, 0.03**2]
    drives = [
        [da.Frame(s.odom, tuple(s.detections or ()), tuple(s.detection_ids or ())) for s in drive]
        for drive in steps
    ]
    start = PoseEstimate(steps[0][0].gt, diagonal(0.0, 0.0, 0.0))
    predicted = PoseEstimate(start.pose, diagonal(0.01, 0.01, 0.09))
    options = [da.compatible(predicted, landmarks, z, r, 0.95) for z in drives[0][0].detections]
    ends = [
        {m.value: da.localize(d, landmarks, start, q, r, m, 0.95) for m in da.Method}
        for d in drives
    ]
    return {
        "input": {
            "landmarks": landmarks, "start": _pose(start.pose), "q": q, "r": r,
            "covariance": predicted.covariance,
            "drives": [
                [
                    {
                        "odom": None if f.odom is None else [f.odom.dx, f.odom.dy, f.odom.dtheta],
                        "detections": [
                            {"bearing": z.bearing, "range": z.range} for z in f.detections
                        ],
                        "ids": f.ids,
                    }
                    for f in d
                ]
                for d in drives
            ],
        },
        "output": {
            "compatible": [[[c.landmark, c.distance] for c in found] for found in options],
            "search": vars(da.joint_compatibility(options, predicted.covariance, r, 0.95)),
            "drives": [
                {
                    name: {
                        "pairs": [t.pairs for t in track],
                        "end": _pose(track[-1].estimate.pose),
                        "covariance": track[-1].estimate.covariance,
                    }
                    for name, track in end.items()
                }
                for end in ends
            ],
        },
    }  # fmt: skip


def _nav(x: NavState) -> dict[str, object]:
    return {"r": x.r, "p": x.p, "v": x.v}


def _bias(b: ImuBias) -> dict[str, object]:
    return {"gyro": b.gyro, "accel": b.accel}


def _imu_samples(count: int) -> tuple[list[ImuSample], list[Step]]:
    path = OUT.parents[2] / "maps" / "scenarios" / "room03_imu_walk.yaml"
    steps = list(episode_of(load_scenario(path)).steps)
    return [s for step in steps for s in step.imu or ()][:count], steps


IMU_NOISE = ImuNoise(0.002, 0.02, 1e-4, 1e-3)
GRAVITY = (0.0, 0.0, -9.81)


def imu_model() -> dict[str, object]:
    samples, _ = _imu_samples(61)
    aligned = align_at_rest(samples, 9.81, 0.3)
    start = NavState(aligned.r, (1.0, 2.0, 0.3), (0.1, 0.0, 0.0))
    count, dt, density, walk, seed = 5000, 0.05, 0.002, 1e-4, 11
    sizes = im.cluster_sizes(count, 5)
    taus = [m * dt for m in sizes]
    deviations = im.allan_deviation(im.record_at_rest(count, dt, density, walk, Rng(seed)), dt, sizes)
    return {
        "input": {
            "samples": [[s.stamp, *s.gyro, *s.accel] for s in samples], "yaw": 0.3, "gravity": 9.81,
            "p": start.p, "v": start.v, "noise": vars(IMU_NOISE), "t": 7.0, "accelBias": 0.05,
            "gyroBias": 0.01, "count": count, "dt": dt, "density": density, "walk": walk, "seed": seed,
        },
        "output": {
            "aligned": {"r": aligned.r, "bias": _bias(aligned.bias)},
            "end": _nav(im.dead_reckon(samples, start, aligned.bias, GRAVITY)[-1]),
            "drift": list(vars(im.drift(7.0, 0.05, 0.01, IMU_NOISE, 9.81)).values()),
            "exact": im.gyro_bias_drift(7.0, 0.01, 9.81),
            "sizes": sizes, "deviations": deviations, "fit": im.fit_allan(taus, deviations),
            "model": [im.allan_model(tau, density, walk) for tau in taus],
        },
    }  # fmt: skip


def imu_preintegration() -> dict[str, object]:
    samples, steps = _imu_samples(121)
    bias, other = ImuBias((0.01, -0.008, 0.005), (0.08, -0.05, 0.1)), ImuBias((0.03,) * 3, (0.0,) * 3)
    pre = preintegrate(samples, bias, IMU_NOISE)
    si = NavState(from_rpy(0.1, -0.2, 0.7), (1.0, 2.0, 0.3), (0.4, -0.1, 0.05))
    end = predict(si, pre, other, GRAVITY)
    sj = NavState(multiply(end.r, from_rpy(0.3, 0.2, -0.1)), (1.2, 2.1, 0.2), (0.3, 0.1, 0.0))
    e, by_i, by_j = imu_factor(pre, si, other, sj, bias, GRAVITY)
    error = ip.correction_error(samples, pre, other, IMU_NOISE)
    keyframes = [0, 2, 4, 6]  # steps, 20 samples each
    segments = [samples[20 * a : 20 * b + 1] for a, b in pairwise(keyframes)]
    poses = [steps[k].gt3 for k in keyframes]
    found = ip.smooth(segments, [p for p in poses if p], 0.002, 0.005, IMU_NOISE, GRAVITY)
    return {
        "input": {
            "samples": [[s.stamp, *s.gyro, *s.accel] for s in samples], "gravity": GRAVITY,
            "noise": vars(IMU_NOISE), "bias": _bias(bias), "other": _bias(other), "si": _nav(si),
            "sj": _nav(sj), "keyframes": keyframes, "poses": [vars(p) for p in poses if p],
        },
        "output": {
            "increment": _nav(pre.increment), "byBias": pre.by_bias, "cov": pre.cov,
            "predicted": _nav(end), "error": {"e": e, "byI": by_i, "byJ": by_j},
            "correction": [vars(error.uncorrected), vars(error.first_order)],
            "states": [_nav(x) for x in found.states], "biases": [_bias(b) for b in found.biases],
            "cost": found.result.history[-1].cost,
        },
    }  # fmt: skip


def _digest(values: Iterable[float], out: int = 0) -> int:
    """Depends on every value and on its place; short enough to store."""
    for v in values:
        out = (out * 31 + int(v)) % 1000003
    return out


def feature_matching() -> dict[str, object]:
    camera = CameraConfig(
        width=120, height=90, fx=100.0, fy=100.0, cx=60.0, cy=45.0, depth_min=0.1, depth_max=20.0,
        sigma_pixel=0.0,
    )  # fmt: skip
    seed, light, sigma, at = 3, Light(0.8, 12.0, 3.0), 1.5, (40, 50)
    first = Pose3(se3.IDENTITY, (0.0, 0.0, 0.0))
    second = Pose3(from_rpy(0.0, -0.12, 0.05), (0.4, 0.0, 0.1))
    options = orb.OrbOptions(count=120, levels=3)
    outputs = []
    for repeated in (False, True):
        rng = Rng(seed)
        scene = fm.room_corner(rng, repeated)
        images = [
            render(scene, camera, first, Light(), rng),
            render(scene, camera, second, light, rng),
        ]
        tensor = cd.structure_tensor(images[1], sigma)
        a, b = (orb.extract(image, options) for image in images)
        pairs = match([f.descriptor for f in a], [f.descriptor for f in b])
        fast = cd.fast_response(images[1])
        outputs.append({
            "images": [_digest(image.ravel()) for image in images],
            "harris": float(cd.harris_response(tensor)[at]),
            "eigenvalues": [float(e[at]) for e in cd.eigenvalues(tensor)],
            "fast": _digest(fast.ravel()),
            "maxima": len(cd.local_maxima(fast, 15.0)),
            "scales": cd.scale_response(images[0], *at, [1.0, 2.0, 4.0]),
            "pixel": corresponding_pixel(scene, camera, first, second, (70.0, 40.0)),
            "features": [[f.u, f.v, f.level, f.angle, f.response] for f in (a + b)[::12]],
            "descriptors": _digest(w for f in a + b for w in f.descriptor),
            "matches": [vars(m) for m in pairs],
            "judged": vars(fm.judge(scene, camera, first, second, a, b, pairs)),
        })  # fmt: skip
    return {
        "input": {
            "camera": vars(camera), "seed": seed, "light": vars(light), "sigma": sigma, "at": at,
            "first": vars(first), "second": vars(second), "options": vars(options),
        },
        "output": outputs,
    }  # fmt: skip


def appearance_based() -> dict[str, object]:
    seed, repeated, count, step, shift = 3, 0.4, 40, 2.0, 0.3
    rng = Rng(seed)
    style = ab.draw_style(40, 3, rng)
    training = ab.drive(ab.build(style, repeated, False, rng), ab.CAMERA, 26, step, 0.0, 30)
    views = ab.drive(ab.build(style, repeated, True, rng), ab.CAMERA, count, step, shift, 31)
    vocabulary = train_vocabulary([d for v in training for d in v.descriptors], 4, 3, rng)
    known = [vocabulary.words(v.descriptors) for v in training]
    weights = idf(known, vocabulary.size)
    words = [vocabulary.words(v.descriptors) for v in views]
    found = ab.candidates([bow_vector(w, weights) for w in words], vocabulary.size, 8, 2)
    correct = [
        c.image >= 0 and ab.same_place(views[t].pose, views[c.image].pose)
        for t, c in enumerate(found)
    ]
    curve = ab.precision_recall([c.score for c in found], correct, 12)
    tree = chow_liu(known, vocabulary.size)
    posteriors = []
    for model in (tree, independent_words(known, vocabulary.size)):
        fab = FabMap(model, known, Detector())
        for w in words[:30]:
            fab.add(w)
        posteriors.append(fab.posterior(words[35], 27))
    draws = Rng(1)
    pairs = [(35, 9), (30, 4), (30, 17)]
    return {
        "input": {
            "seed": seed, "repeated": repeated, "count": count, "step": step, "shift": shift,
            "pairs": pairs,
        },
        "output": {
            "poses": [[v.pose.x, v.pose.y, v.pose.theta] for v in views[::7]],
            "size": vocabulary.size, "words": words[35], "idf": weights,
            "candidates": [vars(c) for c in found], "correct": correct,
            "curve": [vars(p) for p in curve], "best": ab.recall_at_full_precision(curve),
            "tree": vars(tree),
            "posteriors": [{"places": places, "fresh": fresh} for places, fresh in posteriors],
            "neighborhoods": [strongest_neighborhood(places) for places, _ in posteriors],
            "inliers": [
                ab.geometric_inliers(views[a].features, views[b].features, ab.CAMERA, draws)
                for a, b in pairs
            ],
        },
    }  # fmt: skip


def motion_distortion() -> dict[str, object]:
    """The sweep of the hall with the largest distortion, corrected in every way."""
    slug, t, period, bias = "hall01_lidar_loop", 118, 0.1, (0.01, -0.008, 0.005)
    offsets = [0.0, -0.03, -0.1]
    scenario = load_scenario(OUT.parents[2] / "maps" / "scenarios" / f"{slug}.yaml")
    episode = episode_of(scenario)
    step, before = episode.steps[t], episode.steps[t - 1].imu
    assert scenario.spline is not None and episode.lidar is not None and episode.tick is not None
    assert step.cloud is not None and step.imu is not None and step.stamp is not None
    assert before is not None
    spline, lidar = Spline(scenario.spline), Lidar(episode.lidar, episode.tick)
    cloud, samples, time = lidar.decode(step.cloud), [before[-1], *step.imu], step.stamp
    points, truth = distortion.body_points(lidar, cloud), distortion.true_pose(spline, time)
    corrections = []
    for method in distortion.METHODS:
        pose_at = distortion.correction(method, spline, time, period, samples, bias)
        found = distortion.corrected(points, cloud, pose_at, truth)
        corrections.append({
            "rms": found.rms, "points": found.points[::411].tolist(),
            "errors": found.errors[::411].tolist(),
            "coefficients": [distortion.coefficients(method, d, period) for d in offsets],
        })
    return {
        "input": {"scenario": slug, "step": t, "period": period, "bias": bias, "offsets": offsets},
        "output": {
            "velocity": distortion.body_velocity(spline.state(time)),
            "rate": distortion.velocity_rate(spline, time, period),
            "motion": _pose3(distortion.motion(spline, time, period)),
            "corrections": corrections,
        },
    }


def main() -> None:
    golden = {
        "motion_models": motion_models(),
        "range_models": range_models(),
        "trajectory_evaluation": trajectory_evaluation(),
        "nonlinear_least_squares": nonlinear_least_squares(),
        "slam_problem": slam_problem(),
        "lie_groups": lie_groups(),
        "camera_model": camera_model(),
        "ransac": ransac(),
        "epipolar_geometry": epipolar_geometry(),
        "triangulation": triangulation(),
        "perspective_n_point": perspective_n_point(),
        "bundle_adjustment": bundle_adjustment(),
        "variable_ordering": variable_ordering(),
        "sliding_window": sliding_window(),
        "data_association": data_association(),
        "imu_model": imu_model(),
        "imu_preintegration": imu_preintegration(),
        "motion_distortion": motion_distortion(),
        "feature_matching": feature_matching(),
        "appearance_based": appearance_based(),
    }
    OUT.write_text(json.dumps(golden, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
