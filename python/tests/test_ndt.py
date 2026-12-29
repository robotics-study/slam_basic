"""ndt tests: overlapping grids, degenerate cells, one isotropic cluster, and the pinned run.

The scenario run is pinned to exact doubles, which the C++ test of the same name shares. The
estimator never reads Step.odom: rebuilding the episode with a large odometry noise changes not
one bit of the result.
"""

import io
import json
import math

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.geometry import pose_compose, pose_minus
from slam.core.params import ParamError, ParamSet
from slam.core.sim import build_episode
from slam.core.trace import TraceRecorder
from slam.core.types import Pose, Step, Twist
from slam.maps.loader import load_scenario
from slam.registration.ndt import Ndt, build_ndt, ndt_score, ndt_step


def test_config_defaults_and_range_validation() -> None:
    params = ParamSet.from_yaml(config("ndt"))
    assert params.algorithm == "ndt" and params.section == "registration"
    assert params.scenarios == ["room02_diagonal"]
    # The start-pose defaults equal the scenario start — exact binary floats, θ = 0.
    assert params.get_float("x0") == 1.75 and params.get_float("y0") == 1.75
    assert params.get_float("theta_deg") == 0.0
    assert params.get_float("cell_size") == 0.5
    assert params.get_float("lam0") == 1e-6 and params.get_float("eps") == 1e-9
    assert params.get_int("max_iters") == 64
    # Out-of-range sets raise (no silent clamping — the contract is a range check).
    for key, bad in (("cell_size", 0.1), ("lam0", 2.0), ("eps", 0.2), ("max_iters", 0)):
        try:
            params.set(key, bad)
            raise AssertionError(f"expected ParamError for {key} = {bad!r}")
        except ParamError:
            pass


def test_degenerate_inputs_are_identity() -> None:
    """An empty source or target returns the identity twist exactly, and so does a target
    without a cell of at least three distinct points: the score is constant there."""
    id_ = Twist(dx=0.0, dy=0.0, dtheta=0.0)
    assert ndt_step((), ((1.0, 1.0),), 1.0, 1e-6, 1e-9, 64) == id_
    assert ndt_step(((5.0, 5.0),), (), 1.0, 1e-6, 1e-9, 64) == id_
    assert ndt_step(((5.0, 5.0),), ((2.0, 1.0),), 1.0, 1e-6, 1e-9, 64) == id_
    assert all(not dists for _, _, dists in build_ndt(((2.0, 1.0),) * 3, 1.0))


def test_the_grids_overlap_by_half_a_cell() -> None:
    """Three points around the corner of four cells of the first grid. Only the grid shifted in
    both directions holds them in one cell."""
    around = ((0.9, 0.9), (1.1, 0.9), (1.0, 1.1))
    grids = build_ndt(around, 1.0)
    assert [(sx, sy) for sx, sy, _ in grids] == [(0.0, 0.0), (0.5, 0.0), (0.0, 0.5), (0.5, 0.5)]
    assert [len(dists) for _, _, dists in grids] == [0, 0, 0, 1]
    assert ndt_score(((1.0, 0.95),), grids, 1.0, 0.0, 0.0, 0.0) > 0.9
    assert ndt_score(((5.0, 5.0),), grids, 1.0, 0.0, 0.0, 0.0) == 0.0


@pytest.mark.parametrize("slope", [0.0, 1.0, -0.5])
def test_points_on_a_line_get_the_smallest_width(slope: float) -> None:
    """The scatter of points on a line is singular. Its smaller eigenvalue is raised to 0.001 of
    the larger one, and the direction of the line stays an eigenvector."""
    line = tuple((x, 1.5 + slope * (x - 0.5)) for x in (0.2, 0.5, 0.8))
    (_, _, dists), *_ = build_ndt(line, 4.0)
    (_, _, sxx, sxy, syy, det), = dists.values()
    small, large = np.linalg.eigvalsh([[sxx, sxy], [sxy, syy]])
    assert math.isclose(large, 0.18 * (1.0 + slope * slope), rel_tol=1e-12)
    assert math.isclose(small, 0.001 * large, rel_tol=1e-9)
    assert math.isclose(det, small * large, rel_tol=1e-9)
    assert math.isclose(sxy + slope * syy, large * slope, abs_tol=1e-12)


def test_one_round_cluster_does_not_fix_the_heading() -> None:
    """Four points with an isotropic scatter lie in one cell of every grid; the source is the
    same cross shifted by -0.25 in x. The score is highest when the centers coincide. A rotation
    about the center changes no distance, so the solver ends at an arbitrary rotation."""
    tgt = ((0.75, 1.0), (1.25, 1.0), (1.0, 0.75), (1.0, 1.25))
    src = tuple((x - 0.25, y) for x, y in tgt)
    got = ndt_step(src, tgt, 4.0, 1e-6, 1e-9, 64)
    assert got == Twist(0.4992097640419827, -0.14529871193899166, 0.23129438431996552)
    center = pose_compose(Pose(got.dx, got.dy, got.dtheta), Twist(0.75, 1.0, 0.0))
    assert math.isclose(center.x, 1.0, abs_tol=1e-7) and math.isclose(center.y, 1.0, abs_tol=1e-7)
    grids = build_ndt(tgt, 4.0)
    assert math.isclose(ndt_score(src, grids, 4.0, got.dx, got.dy, got.dtheta),
                        ndt_score(src, grids, 4.0, 0.25, 0.0, 0.0), rel_tol=1e-12)
    once = ndt_step(src, tgt, 4.0, 1e-6, 1e-9, 1)
    assert once == Twist(0.3933350965711688, 2.522904895419384e-08, -3.3494029464157076e-08)


def test_update_emits_gauge_then_poses_without_cov() -> None:
    """t = 0 adopts the declared start pose and emits it WITHOUT cov (NDT carries no
    uncertainty model); a scan-less step carries the estimate forward untouched."""
    params = ParamSet.from_yaml(config("ndt"))
    est = Ndt(params)
    buf = io.StringIO()
    with TraceRecorder(buf) as rec:
        est.update(Step(t=0, gt=Pose(0.0, 0.0, 0.0), odom=None, scan=None, obs=None), rec)
        est.update(Step(t=1, gt=Pose(9.0, 9.0, 0.0), odom=Twist(0.25, 0.0, 0.0),
                        scan=None, obs=None), rec)
    events = [json.loads(line) for line in buf.getvalue().splitlines()]
    assert [e["event"] for e in events] == ["pose_estimated", "pose_estimated"]
    assert events[0]["t"] == 0 and events[1]["t"] == 1
    assert events[0]["pose"] == [1.75, 1.75, 0.0]  # the declared start pose, exactly
    assert events[1]["pose"] == [1.75, 1.75, 0.0]   # scan-less step: identity carried
    assert "cov" not in events[0] and "cov" not in events[1]


def test_run_on_scenario_is_registration_not_odometry() -> None:
    """The whole run on room02_diagonal (the demo's exact inputs — no
    sensor params are declared, so the demo injects NOTHING): the start pose is
    emitted verbatim at t = 0, every later step composes one recovered twist, and
    Step.odom NEVER matters — rebuilding the episode with σ_xy = 5.0 changes not one
    bit of any estimate. ATE/RPE pinned to exact doubles (seed 42 pins them in both
    languages); the four composed poses pin every bit between them."""
    sc = load_scenario(SCENARIO_DIR / "room02_diagonal.yaml")
    episode = build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, None,
        sc.sigma_xy, sc.sigma_theta, sc.seed,
    )
    params = ParamSet.from_yaml(config("ndt"))  # no sensor params declared — none injected

    buf = io.StringIO()
    est = Ndt(params)
    result = est.run(episode, TraceRecorder(buf))
    assert len(result.poses) == len(episode.steps) == 5
    events = [json.loads(line) for line in buf.getvalue().splitlines()]
    names = [e["event"] for e in events]
    assert names == ["step_observed", "pose_estimated"] * 5
    pes = [e for e in events if e["event"] == "pose_estimated"]
    assert all("cov" not in e for e in pes)
    # t = 0 is the declared start pose, bit-for-bit; odom arrives at t ≥ 1 (σ = 0 here —
    # the EXACT command, which the estimator never reads anyway).
    assert pes[0]["pose"] == [1.75, 1.75, 0.0]
    assert "odom" not in events[0] and events[2]["odom"] == [0.25, 0.0, 0.0]

    # Every composed pose pinned to the exact double (the twists ride inside them).
    pins = [
        (1.75, 1.75, 0.0),
        (1.99090098004729, 1.7370258536363223, 0.006335029346418913),
        (2.2752171699808086, 1.7735684756510952, -0.01759260348437234),
        (2.5309462865746277, 1.7751116127010225, -0.018190080612316903),
        (2.7943020575090705, 1.7810415915391076, -0.03128009975603651),
    ]
    for k in range(5):
        assert [pes[k]["pose"][i] for i in range(3)] == list(pins[k])

    total = 0.0
    for est_pose, step in zip(result.poses, episode.steps, strict=True):
        dx, dy = est_pose.x - step.gt.x, est_pose.y - step.gt.y
        total += dx * dx + dy * dy
    ate = math.sqrt(total / len(result.poses))
    assert ate == 0.03451671419572298  # pinned — the staircase demo's exact ATE
    total_r = 0.0
    for t in range(1, len(result.poses)):
        e_hat = pose_minus(result.poses[t - 1], result.poses[t])
        e_gt = pose_minus(episode.steps[t - 1].gt, episode.steps[t].gt)
        dx, dy, dt = e_hat.dx - e_gt.dx, e_hat.dy - e_gt.dy, e_hat.dtheta - e_gt.dtheta
        total_r += dx * dx + dy * dy + dt * dt
    assert math.sqrt(total_r / (len(result.poses) - 1)) == 0.030795203259802114

    # The estimator never reads Step.odom: a σ that would swamp any odometry model
    # changes NOTHING here, bit for bit.
    noisy = build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, None,
        5.0, 5.0, sc.seed,
    )
    result_noisy = Ndt(params).run(noisy, None)
    assert [(p.x, p.y, p.theta) for p in result_noisy.poses] == \
           [(p.x, p.y, p.theta) for p in result.poses]
