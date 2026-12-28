"""Reference values of the theory pages for the browser parity check.

Theory pages have no estimator and therefore no trace. Their TypeScript modules are
compared with the numbers that this script computes with the Python implementation
(document/scripts/check-engine-parity.mjs). Each entry holds the inputs and the output,
so the check repeats exactly this computation.

Usage: PYTHONPATH=$PWD/python python tools/web_export/export_theory_golden.py
"""

from __future__ import annotations

import json
from pathlib import Path

from slam.core import se3
from slam.core.camera import back_project, pose_jacobian, project
from slam.core.factors import diagonal, pose_information
from slam.core.geometry import pose_compose
from slam.core.least_squares import Options, Result
from slam.core.metrics import align, aligned_ate_rmse, nees, nees_bounds, relative_error
from slam.core.pose_gaussian import correct, innovation
from slam.core.ransac import Trial
from slam.core.rng import Rng
from slam.core.sim import build_episode
from slam.core.types import CameraConfig, Point, Pose, Pose3, Twist, Vec3, Vec6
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
from slam.maps.loader import load_map, load_scenario
from slam.visual_geometry import camera_model as cm
from slam.visual_geometry import epipolar_geometry as eg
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
        "variable_ordering": variable_ordering(),
        "sliding_window": sliding_window(),
    }
    OUT.write_text(json.dumps(golden, indent=1) + "\n", encoding="utf-8")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
