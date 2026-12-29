"""fastslam_1 tests: the Rao-Blackwellized factorization, the importance weight, the
persistent landmark tree, resampling, and pinned runs.

The theory is checked against quantities computed another way: the importance weight
against numerical integration over the landmark, the noise-free limit against ground truth
and EKF-SLAM (with a known trajectory both run the same landmark EKFs), and the pose and
landmark marginals of many particles against the EKF. The pinned scenario numbers are
bit-identical in C++ (cpp/tests/test_fastslam_1.cpp)."""

from __future__ import annotations

import io
import json
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from conftest import SCENARIO_DIR, config

from slam.core.geometry import pose_compose, robot_to_world
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet, ParamValue
from slam.core.particles import pose_statistics
from slam.core.rng import Stream, substream
from slam.core.sim import build_episode
from slam.core.trace import TraceRecorder
from slam.core.types import Detection, Episode, LandmarkObs, Pose, Step, Twist
from slam.demos.demo_common import run
from slam.filter_based.ekf_slam import EkfSlam
from slam.filter_based.fastslam_1 import Branch, FastSlam1, LandmarkGaussian, LandmarkTree
from slam.maps.loader import load_scenario

EXACT: dict[str, ParamValue] = {"sigma_xy": 0.0, "sigma_theta": 0.0}


def _params(algo: str = "fastslam_1", **overrides: ParamValue) -> ParamSet:
    params = ParamSet.from_yaml(config(algo))
    for key, value in overrides.items():
        params.set(key, value)
    return params


def _episode(name: str = "office01_landmarks", *, exact_odom: bool = False) -> Episode:
    sc = load_scenario(SCENARIO_DIR / f"{name}.yaml")
    noise = (0.0, 0.0) if exact_odom else (sc.sigma_xy, sc.sigma_theta)
    return build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks, *noise, sc.seed
    )


def _ring_params(**overrides: ParamValue) -> ParamSet:
    return _params(x0=1.875, y0=1.375, theta_deg=90.0, **overrides)


def _trace(est: FastSlam1, episode: Episode) -> list[dict[str, object]]:
    buf = io.StringIO()
    est.run(episode, TraceRecorder(buf))
    return [json.loads(line) for line in buf.getvalue().splitlines()]


def _step(t: int, obs: tuple[LandmarkObs, ...], odom: Twist | None = None) -> Step:
    return Step(t=t, gt=Pose(0.0, 0.0, 0.0), odom=odom, scan=None, obs=obs)


def _detections(t: int, *detections: Detection) -> Step:
    return Step(
        t=t, gt=Pose(0.0, 0.0, 0.0), odom=None, scan=None, obs=None, detections=detections,
        detection_ids=(0,) * len(detections),
    )


# --- parameters ----------------------------------------------------------------


def test_config_defaults_and_range_validation() -> None:
    params = _params()
    assert params.algorithm == "fastslam_1" and params.section == "filter_based"
    assert params.scenarios == ["office01_landmarks", "loop01_ring", "office01_unknown_ids"]
    assert params.get_int("n_particles") == 100
    assert params.get_float("resample_threshold") == 0.5
    assert params.get_float("new_landmark_likelihood") == 0.03
    for key, bad in (
        ("n_particles", 0), ("n_particles", 5000), ("resample_threshold", 1.5),
        ("resample_threshold", -0.1), ("sigma_range", 0.0), ("sigma_bearing", 0.0),
        ("new_landmark_likelihood", 0.0), ("sigma_xy", -0.1),
    ):
        with pytest.raises(ParamError):
            params.set(key, bad)


# --- landmark tree -------------------------------------------------------------


def _leaf(value: float) -> LandmarkGaussian:
    return LandmarkGaussian(value, -value, 1.0, 0.0, 1.0)


def _nodes(node: object) -> set[int]:
    if isinstance(node, Branch):
        return {id(node)} | _nodes(node.left) | _nodes(node.right)
    return set() if node is None else {id(node)}


def test_tree_agrees_with_a_list_and_stays_balanced() -> None:
    tree = LandmarkTree()
    plain: list[LandmarkGaussian] = []
    rng = substream(3, Stream.ESTIMATOR)
    for k in range(200):
        if not plain or rng.uniform01() < 0.4:
            tree = tree.appended(_leaf(float(k)))
            plain.append(_leaf(float(k)))
        else:
            slot = int(rng.uniform01() * len(plain))
            tree = tree.replaced(slot, _leaf(float(k)))
            plain[slot] = _leaf(float(k))
        assert tree.size == len(plain)
        assert tree.depth == math.ceil(math.log2(len(plain)))
        assert [tree.get(s) for s in range(tree.size)] == plain


def test_tree_update_copies_one_path_and_leaves_the_old_tree_valid() -> None:
    old = LandmarkTree()
    for k in range(8):
        old = old.appended(_leaf(float(k)))
    new = old.replaced(2, _leaf(99.0))
    # Eight leaves: 15 nodes. An update creates the leaf and the 3 inner nodes above it.
    assert len(_nodes(old.root)) == 15
    assert len(_nodes(new.root) - _nodes(old.root)) == 4
    assert old.get(2) == _leaf(2.0) and new.get(2) == _leaf(99.0)
    assert all(new.get(s) is old.get(s) for s in range(8) if s != 2)


# --- landmark EKF and importance weight ------------------------------------------


def _likelihood(est: FastSlam1, pose: Pose, z: Detection, mx: np.ndarray, my: np.ndarray
                ) -> np.ndarray:
    """N(z; h(pose, m), R) on a grid of landmark positions, without any linearization."""
    dx, dy = mx - pose.x, my - pose.y
    e_r = z.range - np.hypot(dx, dy)
    e_b = z.bearing - (np.arctan2(dy, dx) - pose.theta)
    e_b = (e_b + math.pi) % (2.0 * math.pi) - math.pi
    norm = 2.0 * math.pi * math.sqrt(est._r_range * est._r_bearing)
    return np.exp(-0.5 * (e_r**2 / est._r_range + e_b**2 / est._r_bearing)) / norm


def test_weight_is_the_likelihood_with_the_landmark_integrated_out() -> None:
    """w = ∫ p(z | x, m) N(m; μ, Σ) dm, evaluated by numerical integration."""
    est = FastSlam1(_params())
    pose = Pose(0.3, -0.2, 0.4)
    lm = LandmarkGaussian(2.9, 1.8, 0.004, 0.001, 0.003)
    cov = np.array([[lm.s00, lm.s01], [lm.s01, lm.s11]])
    axis = np.linspace(-0.45, 0.45, 901)
    gx, gy = np.meshgrid(axis, axis, indexing="ij")
    inv = np.linalg.inv(cov)
    prior = np.exp(
        -0.5 * (inv[0, 0] * gx**2 + 2.0 * inv[0, 1] * gx * gy + inv[1, 1] * gy**2)
    ) / (2.0 * math.pi * math.sqrt(np.linalg.det(cov)))
    cell = (axis[1] - axis[0]) ** 2
    for z in (Detection(0.25, 3.25), Detection(0.20, 3.35), Detection(0.31, 3.2)):
        integral = float(np.sum(_likelihood(est, pose, z, lm.x + gx, lm.y + gy) * prior) * cell)
        _, ll = est._corrected(pose, lm, z)
        assert math.exp(ll) / (2.0 * math.pi) == pytest.approx(integral, rel=0.03)


def test_flat_prior_likelihood_is_the_same_at_every_pose() -> None:
    """Why a new landmark leaves the weights alone: ∫ N(z; h(x, m), R) dm = E[r] over
    r ~ N(z_r, σ_r²), i.e. z_r, whatever the pose x of the particle."""
    est = FastSlam1(_params())
    z = Detection(0.5, 2.0)
    axis = np.linspace(-0.6, 0.6, 801)
    cell = (axis[1] - axis[0]) ** 2
    for pose in (Pose(0.0, 0.0, 0.0), Pose(3.0, -1.0, 2.5)):
        cx, cy = robot_to_world((2.0 * math.cos(0.5), 2.0 * math.sin(0.5)), pose)
        gx, gy = np.meshgrid(cx + axis, cy + axis, indexing="ij")
        assert float(np.sum(_likelihood(est, pose, z, gx, gy)) * cell) == pytest.approx(
            2.0, rel=1e-3
        )


def test_landmark_update_matches_the_matrix_form_of_the_ekf() -> None:
    est = FastSlam1(_params())
    pose = Pose(0.3, -0.2, 0.4)
    lm = LandmarkGaussian(2.9, 1.8, 0.04, 0.01, 0.03)
    z = Detection(0.25, 3.4)
    dx, dy = lm.x - pose.x, lm.y - pose.y
    r = math.hypot(dx, dy)
    b = np.array([[dx / r, dy / r], [-dy / r**2, dx / r**2]])
    sigma = np.array([[lm.s00, lm.s01], [lm.s01, lm.s11]])
    noise = np.diag([est._r_range, est._r_bearing])
    y = np.array([z.range - r, z.bearing - (math.atan2(dy, dx) - pose.theta)])
    s = b @ sigma @ b.T + noise
    gain = sigma @ b.T @ np.linalg.inv(s)
    mean = np.array([lm.x, lm.y]) + gain @ y
    cov = (np.eye(2) - gain @ b) @ sigma
    got, ll = est._corrected(pose, lm, z)
    assert [got.x, got.y] == pytest.approx(mean)
    assert [got.s00, got.s01, got.s11] == pytest.approx([cov[0, 0], cov[0, 1], cov[1, 1]])
    assert ll == pytest.approx(
        -0.5 * (y @ np.linalg.inv(s) @ y + math.log(float(np.linalg.det(s))))
    )


def test_new_landmark_covariance_is_the_back_projected_noise() -> None:
    est = FastSlam1(_params())
    pose = Pose(1.0, 2.0, 0.7)
    lm = est._initial(pose, Detection(0.4, 3.0))
    b = np.array([[math.cos(1.1), math.sin(1.1)], [-math.sin(1.1) / 3.0, math.cos(1.1) / 3.0]])
    b_inv = np.linalg.inv(b)
    cov = b_inv @ np.diag([est._r_range, est._r_bearing]) @ b_inv.T
    assert [lm.x, lm.y] == pytest.approx([1.0 + 3.0 * math.cos(1.1), 2.0 + 3.0 * math.sin(1.1)])
    assert [lm.s00, lm.s01, lm.s11] == pytest.approx([cov[0, 0], cov[0, 1], cov[1, 1]])


# --- weights and resampling ------------------------------------------------------


def test_new_landmarks_do_not_change_the_weights() -> None:
    est = FastSlam1(_params(n_particles=20))
    est.update(_step(0, ()), None)
    est.update(_step(1, (LandmarkObs(4, 0.3, 2.0),), Twist(0.4, 0.0, 0.0)), None)
    assert est._w == [1.0 / 20] * 20
    est.update(_step(2, (LandmarkObs(4, 0.4, 1.7),), Twist(0.4, 0.0, 0.0)), None)
    assert len(set(est._w)) > 1


@pytest.mark.parametrize("threshold", [0.0, 0.5, 1.0])
def test_resample_threshold(threshold: float) -> None:
    est = FastSlam1(_params(resample_threshold=threshold))
    events = _trace(est, _episode())
    clouds = [e for e in events if e["event"] == "particles_updated"]
    resampled = [e["t"] for e in clouds if "ancestors" in e]
    if threshold == 0.0:
        assert resampled == []
    elif threshold == 1.0:
        assert resampled == list(range(1, 25))  # every step that saw a known landmark
    else:
        assert 0 < len(resampled) <= 24
    for e in clouds:
        weights = [p[3] for p in e["particles"]]  # type: ignore[attr-defined]
        assert sum(weights) == pytest.approx(1.0)
        if "ancestors" in e:
            assert set(weights) == {1.0 / 100}


def test_systematic_resampling_keeps_expected_counts() -> None:
    """Particle i gets ⌊M·w_i⌋ or ⌈M·w_i⌉ children, and ancestors never decrease."""
    est = FastSlam1(_params(n_particles=8, resample_threshold=1.0))
    weights = [0.4, 0.05, 0.05, 0.3, 0.0, 0.1, 0.05, 0.05]
    est._w = list(weights)
    est._particles = [Pose(float(i), 0.0, 0.0) for i in range(8)]
    ancestors = est._resample()
    assert ancestors is not None and ancestors == sorted(ancestors)
    for i, w in enumerate(weights):
        assert math.floor(8 * w) <= ancestors.count(i) <= math.ceil(8 * w)
    assert [p.x for p in est._particles] == [float(a) for a in ancestors]


def test_weights_survive_likelihoods_that_underflow() -> None:
    est = FastSlam1(_params(n_particles=3))
    est._reweight([-5000.0, -5001.0, -9000.0])
    assert est._w[0] == pytest.approx(1.0 / (1.0 + math.exp(-1.0)))
    # All weight on a particle that underflows: the weights are kept instead of 0/0.
    est._w = [0.0, 0.0, 1.0]
    est._reweight([0.0, -1.0, -9000.0])
    assert est._w == [0.0, 0.0, 1.0]


def test_draw_order_is_x_y_theta_per_particle() -> None:
    est = FastSlam1(_params(n_particles=3, seed=7))
    est.update(_step(0, ()), None)
    assert est._particles == [Pose(0.875, 4.625, 0.0)] * 3  # t = 0 draws nothing
    u = Twist(0.4, 0.1, 0.2)
    est.update(_step(1, (), u), None)
    rng = substream(7, Stream.ESTIMATOR)
    for p in est._particles:
        ex, ey, et = rng.gaussian(0, 0.05), rng.gaussian(0, 0.05), rng.gaussian(0, 0.035)
        assert p == pose_compose(
            Pose(0.875, 4.625, 0.0), Twist(u.dx + ex, u.dy + ey, u.dtheta + et)
        )
    assert est._rng.next_u64() == rng.next_u64()  # no resampling, no further draw


# --- limits ---------------------------------------------------------------------


def test_known_trajectory_reduces_to_the_landmark_ekfs_of_ekf_slam() -> None:
    """σ_xy = σ_θ = 0 with noise-free odometry: every particle is the true trajectory, so
    the estimate is the conditional p(m | x_{1:t}, z), which EKF-SLAM computes as well."""
    episode = _episode(exact_odom=True)
    result = FastSlam1(_params(n_particles=5, **EXACT)).run(episode, None)
    ekf = EkfSlam(_params("ekf_slam", **EXACT)).run(episode, None)
    for est, step in zip(result.poses, episode.steps, strict=True):
        assert [est.x, est.y, est.theta] == pytest.approx(
            [step.gt.x, step.gt.y, step.gt.theta], abs=1e-12
        )
    assert result.landmarks is not None and ekf.landmarks is not None
    for a, b in zip(result.landmarks, ekf.landmarks, strict=True):
        assert a.id == b.id
        assert [a.x, a.y, a.sx, a.sy] == pytest.approx([b.x, b.y, b.sx, b.sy], abs=1e-9)


def test_many_particles_approach_the_ekf_marginals() -> None:
    """Early in the run the posterior is close to Gaussian, so the particle marginals of
    the pose and the landmark mixtures must agree with EKF-SLAM."""
    episode = _episode()
    short = replace(episode, steps=episode.steps[:4])
    est = FastSlam1(_params(n_particles=4000))
    result = est.run(short, None)
    ekf = EkfSlam(_params("ekf_slam"))
    reference = ekf.run(short, None)
    _, std = pose_statistics(est._particles, est._w)
    for i in range(3):
        assert std[i] == pytest.approx(math.sqrt(ekf._p[i][i]), rel=0.15)
    p, q = result.poses[-1], reference.poses[-1]
    assert math.hypot(p.x - q.x, p.y - q.y) < 0.01
    assert result.landmarks is not None and reference.landmarks is not None
    for a, b in zip(result.landmarks, reference.landmarks, strict=True):
        assert a.sx == pytest.approx(b.sx, rel=0.15) and a.sy == pytest.approx(b.sy, rel=0.15)


def test_single_particle_is_dead_reckoning_with_one_noise_sample() -> None:
    episode = _episode()
    result = FastSlam1(_params(n_particles=1)).run(episode, None)
    rng = substream(42, Stream.ESTIMATOR)
    pose = Pose(0.875, 4.625, 0.0)
    for step, got in zip(episode.steps, result.poses, strict=True):
        if step.odom is not None:
            ex, ey, et = rng.gaussian(0, 0.05), rng.gaussian(0, 0.05), rng.gaussian(0, 0.035)
            u = step.odom
            pose = pose_compose(pose, Twist(u.dx + ex, u.dy + ey, u.dtheta + et))
        assert [got.x, got.y, got.theta] == pytest.approx([pose.x, pose.y, pose.theta])


# --- unknown ids ------------------------------------------------------------------


def _single(**overrides: ParamValue) -> FastSlam1:
    return FastSlam1(_params(n_particles=1, x0=0.0, y0=0.0, **overrides))


def test_association_takes_the_most_likely_landmark_or_adds_one() -> None:
    est = _single()
    est.update(_detections(0, Detection(0.0, 3.0), Detection(0.5, 3.0)), None)
    assert est._maps[0].size == 2  # landmarks added in a step are no candidates in it
    before = est._maps[0]
    est.update(_detections(1, Detection(0.46, 3.02)), None)
    assert est._maps[0].size == 2
    assert est._maps[0].get(0) is before.get(0) and est._maps[0].get(1) != before.get(1)
    est.update(_detections(2, Detection(-1.5, 3.0)), None)
    assert est._maps[0].size == 3


def test_association_depends_on_the_pose_of_the_particle() -> None:
    """One detection, two heading hypotheses, two different correspondences."""
    est = FastSlam1(_params(n_particles=2, x0=0.0, y0=0.0))
    est.update(_detections(0, Detection(0.0, 3.0), Detection(0.3, 3.0)), None)
    before = est._maps[0]
    est._particles = [Pose(0.0, 0.0, 0.0), Pose(0.0, 0.0, 0.3)]
    est._threshold = 0.0
    est.update(_detections(1, Detection(0.0, 3.0)), None)
    assert est._maps[0].get(0) != before.get(0) and est._maps[0].get(1) is before.get(1)
    assert est._maps[1].get(1) != before.get(1) and est._maps[1].get(0) == before.get(0)


def test_threshold_is_the_weight_of_a_new_landmark() -> None:
    """Two particles, one of which must explain the detection by a new landmark: their
    weight ratio is new_landmark_likelihood over the likelihood of the match."""
    est = FastSlam1(_params(n_particles=2, x0=0.0, y0=0.0, resample_threshold=0.0))
    est.update(_detections(0, Detection(0.0, 3.0)), None)
    lm = est._maps[0].get(0)
    est._particles = [Pose(0.0, 0.0, 0.0), Pose(0.0, 0.0, 1.0)]
    z = Detection(0.0, 3.0)
    _, ll = est._corrected(est._particles[0], lm, z)
    est.update(_detections(1, z), None)
    assert [tree.size for tree in est._maps] == [1, 2]
    assert est._w[1] / est._w[0] == pytest.approx(0.03 / (math.exp(ll) / (2.0 * math.pi)))


def test_unknown_ids_report_the_map_of_the_best_particle() -> None:
    episode = _episode("office01_unknown_ids")
    est = FastSlam1(_params())
    events = _trace(est, episode)
    last_map = [e for e in events if e["event"] == "landmarks_updated"][-1]["estimated"]
    cloud = [e for e in events if e["event"] == "particles_updated"][-1]["particles"]
    maps = [e for e in events if e["event"] == "particle_maps_updated"][-1]["maps"]
    weights = [p[3] for p in cloud]  # type: ignore[attr-defined]
    best = weights.index(max(weights))
    assert [[e["id"], e["x"], e["y"]] for e in last_map] == maps[best]  # type: ignore
    metrics = evaluate(est.finalize(None), episode)
    assert "landmark_rmse" not in metrics  # slots are not ground-truth ids
    assert metrics["ate_rmse"] == pytest.approx(0.11335055197662114, abs=1e-12)


# --- scenario runs -----------------------------------------------------------------


def test_events_and_ancestry() -> None:
    est = FastSlam1(_ring_params())
    events = _trace(est, _episode("loop01_ring"))
    assert [e["event"] for e in events] == [
        "step_observed", "pose_estimated", "particles_updated", "particle_maps_updated",
        "landmarks_updated",
    ] * 59
    # The number of distinct ancestors that the final particles have at a step can only
    # shrink going back in time: this is particle depletion.
    alive = set(range(100))
    counts = []
    for e in reversed([e for e in events if e["event"] == "particles_updated"]):
        counts.append(len(alive))
        if "ancestors" in e:
            alive = {e["ancestors"][i] for i in alive}  # type: ignore[index]
    assert counts == sorted(counts, reverse=True)
    assert counts[0] == 100 and counts[-1] < 5


@pytest.mark.parametrize(
    ("name", "ate", "rpe", "lm"),
    [
        ("office01_landmarks", 0.107963933672663, 0.05718206841523717, 0.11996018052586054),
        ("loop01_ring", 0.18861080691335352, 0.07757079715996967, 0.09824217487050971),
    ],
)
def test_scenario_metrics_are_pinned(name: str, ate: float, rpe: float, lm: float) -> None:
    params = _ring_params() if name == "loop01_ring" else _params()
    episode = _episode(name)
    metrics = evaluate(FastSlam1(params).run(episode, None), episode)
    assert metrics["ate_rmse"] == pytest.approx(ate, abs=1e-12)
    assert metrics["rpe_rmse"] == pytest.approx(rpe, abs=1e-12)
    assert metrics["landmark_rmse"] == pytest.approx(lm, abs=1e-12)


def test_demo_starts_from_the_first_pose_of_the_scenario(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    trace = tmp_path / "t.jsonl"
    monkeypatch.setattr(sys, "argv", [
        "demo", "--scenario", str(SCENARIO_DIR / "loop01_ring.yaml"),
        "--params", str(config("fastslam_1")), "--trace", str(trace),
    ])
    run("fastslam_1", FastSlam1)
    events = [json.loads(line) for line in trace.read_text(encoding="utf-8").splitlines()]
    params = events[0]["params"]
    assert (params["x0"], params["y0"], params["theta_deg"]) == (1.875, 1.375, 90.0)
    assert events[2]["pose"] == pytest.approx(events[1]["gt"], abs=1e-12)
