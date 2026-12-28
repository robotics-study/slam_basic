"""robust_backend tests: weights against their losses, pairwise consistency, scenarios."""

from __future__ import annotations

import io
import itertools
import json
import math
from collections.abc import Callable

import pytest
from conftest import SCENARIO_DIR, config

from slam.core.estimator import Capability
from slam.core.factors import diagonal
from slam.core.geometry import pose_compose, pose_minus
from slam.core.metrics import evaluate
from slam.core.params import ParamError, ParamSet
from slam.core.rng import Rng
from slam.core.sim import build_episode
from slam.core.trace import TraceRecorder
from slam.core.types import Episode, Pose, Twist
from slam.graph_based.pairwise_consistency import (
    Loop,
    Odometry,
    Relative,
    compound,
    consistent_set,
    inverse,
    loop_error,
    maximum_clique,
)
from slam.graph_based.robust_backend import RobustBackend
from slam.graph_based.robust_loss import (
    GraduatedNonConvexity,
    cauchy,
    dynamic_covariance_scaling,
    huber,
    max_mixture,
)
from slam.maps.loader import load_scenario

PHI = 11.345


def _params(**values: float | int | str) -> ParamSet:
    params = ParamSet.from_yaml(config("robust_backend"))
    for key, value in values.items():
        params.set(key, value)
    return params


def _episode(name: str, seed: int | None = None) -> tuple[Episode, list[bool]]:
    sc = load_scenario(SCENARIO_DIR / f"{name}.yaml")
    episode = build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks,
        sc.sigma_xy, sc.sigma_theta, sc.seed if seed is None else seed, loops=sc.loops,
    )
    return episode, [ok for step in episode.steps for ok in step.loop_inliers or ()]


# --- weights ------------------------------------------------------------------


def _dcs_loss(chi2: float) -> float:
    return chi2 if chi2 <= PHI else PHI * (3.0 * chi2 - PHI) / (PHI + chi2)


@pytest.mark.parametrize(
    ("weight", "loss"),
    [
        (huber, lambda c: c if c <= PHI else 2.0 * math.sqrt(PHI * c) - PHI),
        (cauchy, lambda c: PHI * math.log(1.0 + c / PHI)),
        (dynamic_covariance_scaling, _dcs_loss),
    ],
)
def test_weight_is_the_derivative_of_the_loss(
    weight: Callable[[float, float], float], loss: Callable[[float], float]
) -> None:
    for chi2 in (0.5, 5.0, 11.0, 12.0, 50.0, 5000.0):
        h = 1e-5 * chi2
        slope = (loss(chi2 + h) - loss(chi2 - h)) / (2.0 * h)
        assert weight(chi2, PHI) == pytest.approx(slope, rel=1e-6)


def test_switch_minimizes_the_joint_cost_in_closed_form() -> None:
    """min over s of s^2 chi2 + (1 - s)^2 Phi is attained at Phi / (Phi + chi2)."""
    for chi2 in (0.1, 3.0, 40.0):
        s = PHI / (PHI + chi2)

        def cost(v: float, chi2: float = chi2) -> float:
            return v * v * chi2 + (1.0 - v) * (1.0 - v) * PHI

        assert cost(s) == pytest.approx(PHI * chi2 / (PHI + chi2))
        assert cost(s) < min(cost(s - 1e-3), cost(s + 1e-3))
        # DCS keeps s = 1 up to Phi and is twice the switch of that minimum beyond.
        assert math.sqrt(dynamic_covariance_scaling(chi2, PHI)) == pytest.approx(min(1.0, 2.0 * s))


def test_max_mixture_switches_at_the_equality_of_both_components() -> None:
    w, s = 0.1, 1e-7
    switch = (2.0 * math.log((1.0 - w) / w) - 3.0 * math.log(s)) / (1.0 - s)
    assert switch == pytest.approx(52.75, abs=0.01)
    assert max_mixture(switch - 1e-6, w, s) == 1.0
    assert max_mixture(switch + 1e-6, w, s) == s


def test_gnc_weight_minimizes_the_surrogate_with_its_penalty() -> None:
    """Black-Rangarajan duality: w minimizes w chi2 + mu (1 - w) / (mu + w) c^2."""
    gnc = GraduatedNonConvexity(PHI)
    for mu, chi2 in itertools.product((0.01, 0.5, 3.0, 40.0), (0.05, 5.0, 11.0, 13.0, 300.0)):
        w = gnc.weight(chi2, mu)

        def cost(v: float, chi2: float = chi2, mu: float = mu) -> float:
            return v * chi2 + mu * (1.0 - v) / (mu + v) * PHI

        best = min(cost(k / 1000.0) for k in range(1001))
        assert 0.0 <= w <= 1.0 and cost(w) <= best + 1e-9


def test_gnc_limits_and_schedule() -> None:
    gnc = GraduatedNonConvexity(PHI)
    assert gnc.weights(0, [1e6, 0.0]) == [1.0, 1.0]
    first = gnc.weights(1, [1e4, 1.0])
    assert first[0] < 1e-3 and 0.0 < first[1] < 1.0  # the largest error sits at the zero of w
    for k in range(2, 60):
        last = gnc.weights(k, [PHI * 1.01, PHI * 0.99])
    assert last == [0.0, 1.0]  # truncated least squares
    calm = GraduatedNonConvexity(PHI)
    assert calm.weights(1, [1.0, 2.0]) == [1.0, 1.0]
    assert calm.weights(2, [1e9, 2.0]) == [1.0, 1.0]
    assert calm.weights(1, []) == []


# --- pairwise consistency -------------------------------------------------------


def test_compound_and_inverse_covariance_match_samples() -> None:
    rng = Rng(5)
    a = Relative(Pose(1.0, 0.5, 0.7), diagonal(4e-4, 4e-4, 1e-4))
    b = Relative(Pose(2.0, -1.0, -0.4), diagonal(1e-4, 1e-4, 4e-4))
    both, back = compound(a, b), inverse(a)

    def as_pose(d: Twist) -> Pose:
        return Pose(d.dx, d.dy, d.dtheta)

    n = 20000
    for predicted, draw in (
        (both, lambda p, q: pose_compose(p, Twist(q.x, q.y, q.theta))),
        (back, lambda p, _q: as_pose(pose_minus(p, Pose(0.0, 0.0, 0.0)))),
    ):
        deviations = []
        for _ in range(n):
            p, q = (
                Pose(
                    r.mean.x + rng.gaussian(0.0, math.sqrt(r.covariance[0][0])),
                    r.mean.y + rng.gaussian(0.0, math.sqrt(r.covariance[1][1])),
                    r.mean.theta + rng.gaussian(0.0, math.sqrt(r.covariance[2][2])),
                )
                for r in (a, b)
            )
            x = draw(p, q)
            m = predicted.mean
            deviations.append((x.x - m.x, x.y - m.y, x.theta - m.theta))
        for i in range(3):
            for j in range(3):
                sample = sum(d[i] * d[j] for d in deviations) / n
                assert sample == pytest.approx(predicted.covariance[i][j], abs=5e-5)


def test_loop_error_is_chi_square_for_correct_loops() -> None:
    """Zero without noise; with noise the mean over many draws is the 3 degrees of freedom."""
    exact = [Twist(0.5, 0.0, 0.1)] * 40
    poses = [Pose(0.0, 0.0, 0.0)]
    for u in exact:
        poses.append(pose_compose(poses[-1], u))
    cov, loop_cov = diagonal(1e-4, 1e-4, 1e-6), diagonal(1e-4, 1e-4, 1e-5)
    clean = [Loop(i, j, pose_minus(poses[i], poses[j])) for i, j in ((2, 30), (8, 38))]
    assert loop_error(clean[0], clean[1], Odometry(exact, cov), loop_cov) < 1e-18

    rng = Rng(9)

    def noisy(u: Twist, c: list[list[float]]) -> Twist:
        e = [rng.gaussian(0.0, math.sqrt(c[k][k])) for k in range(3)]
        return Twist(u.dx + e[0], u.dy + e[1], u.dtheta + e[2])

    total = 0.0
    n = 1500
    for _ in range(n):
        odometry = Odometry([noisy(u, cov) for u in exact], cov)
        a, b = (Loop(c.i, c.j, noisy(c.d, loop_cov)) for c in clean)
        total += loop_error(a, b, odometry, loop_cov)
    assert total / n == pytest.approx(3.0, abs=0.25)


def test_loop_error_without_covariance_is_infinite() -> None:
    zero = diagonal(0.0, 0.0, 0.0)
    loop = Loop(0, 1, Twist(1.0, 0.0, 0.0))
    assert loop_error(loop, loop, Odometry([Twist(1.0, 0.0, 0.0)], zero), zero) == math.inf


def test_maximum_clique_matches_exhaustive_search() -> None:
    rng = Rng(11)
    for density in (0.3, 0.6, 0.9):
        for _ in range(10):
            n = 10
            adjacent = [[False] * n for _ in range(n)]
            for a, b in itertools.combinations(range(n), 2):
                adjacent[a][b] = adjacent[b][a] = rng.bernoulli(density)
            size = max(
                len(s)
                for r in range(n + 1)
                for s in itertools.combinations(range(n), r)
                if all(adjacent[a][b] for a, b in itertools.combinations(s, 2))
            )
            found = maximum_clique(adjacent)
            assert len(found) == size
            assert all(adjacent[a][b] for a, b in itertools.combinations(found, 2))
    assert maximum_clique([]) == []


def test_pairwise_consistency_rejects_the_wrong_loops() -> None:
    episode, truth = _episode("loop01_wrong_loops")
    loops = [Loop(c.i, s.t, c.d) for s in episode.steps for c in s.loops or ()]
    odometry = Odometry([s.odom for s in episode.steps if s.odom is not None],
                        diagonal(0.0025, 0.0025, 0.035**2))
    kept = consistent_set(loops, odometry, diagonal(0.0025, 0.0025, 0.0004), PHI)
    assert [k in kept for k in range(len(loops))] == truth


# --- estimator ------------------------------------------------------------------

PINNED = {
    "quadratic": 6.30248,
    "huber": 2.68265,
    "cauchy": 0.27873,
    "switchable": 0.28524,
    "dcs": 0.28707,
    "max_mixture": 0.28710,
    "gnc": 0.28710,
    "pcm": 0.28710,
}


def test_config_and_validation() -> None:
    params = _params()
    assert (params.algorithm, params.section) == ("robust_backend", "graph_based")
    for key, bad in (("threshold", 0.0), ("method", "tukey"), ("null_scale", 1.0)):
        with pytest.raises(ParamError):
            params.set(key, bad)
    estimator = RobustBackend(params)
    assert estimator.name == "robust_backend"
    assert estimator.required_capabilities() == {Capability.LOOP_CLOSURES}


@pytest.mark.parametrize("method", list(PINNED))
def test_accuracy_with_wrong_loop_closures_is_pinned(method: str) -> None:
    episode, _ = _episode("loop01_wrong_loops")
    metrics = evaluate(RobustBackend(_params(method=method)).run(episode), episode)
    assert metrics["ate_rmse"] == pytest.approx(PINNED[method], abs=2e-5)


def _final_weights(method: str, episode: Episode) -> tuple[list[float], list[list[float]]]:
    buffer = io.StringIO()
    RobustBackend(_params(method=method)).run(episode, TraceRecorder(buffer))
    events = [json.loads(line) for line in buffer.getvalue().splitlines()]
    last = [e for e in events if e["event"] == "trajectory_found"][-1]
    return last["loop_weights"], last["poses"]


@pytest.mark.parametrize("method", ["gnc", "dcs"])
def test_weights_separate_correct_from_wrong_loop_closures(method: str) -> None:
    episode, truth = _episode("loop01_ambiguous_places")
    weights, _ = _final_weights(method, episode)
    assert [w > 0.5 for w in weights] == truth


def test_consistent_wrong_loops_form_the_larger_clique() -> None:
    """The aliased loop closures agree with each other and outnumber the correct ones, so
    pairwise consistency keeps exactly the wrong set."""
    episode, truth = _episode("loop01_ambiguous_places")
    weights, _ = _final_weights("pcm", episode)
    assert truth.count(True) < truth.count(False)
    assert not any(w > 0.5 and ok for w, ok in zip(weights, truth, strict=True))


def test_switches_settle_at_their_closed_form() -> None:
    """At the joint minimum every switch equals Phi / (Phi + chi2) of its loop closure."""
    episode, _ = _episode("loop01_ambiguous_places")
    weights, poses = _final_weights("switchable", episode)
    loops = [(c.i, s.t, c.d) for s in episode.steps for c in s.loops or ()]
    for w, (i, j, d) in zip(weights, loops, strict=True):
        h = pose_minus(Pose(*poses[i]), Pose(*poses[j]))
        e_theta = (d.dtheta - h.dtheta + math.pi) % (2.0 * math.pi) - math.pi
        chi2 = ((d.dx - h.dx) ** 2 + (d.dy - h.dy) ** 2) / 0.05**2 + e_theta**2 / 0.02**2
        assert math.sqrt(w) == pytest.approx(PHI / (PHI + chi2), rel=1e-4)
