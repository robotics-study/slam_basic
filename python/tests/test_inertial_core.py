"""core.strapdown, core.preintegration and core.error_state: identities, numerical
derivatives, and agreement with independent formulations of the same estimate."""

import math
import random
from dataclasses import replace

import numpy as np
import pytest

from slam.core.error_state import (
    DIM,
    Belief,
    InertialState,
    Information,
    iterated_update,
    minus,
    plus,
    propagate,
    reset,
    square_root,
)
from slam.core.least_squares import Matrix, Options, Residual, Variable, Vector, optimize, zeros
from slam.core.linalg import matmul, spd_inverse
from slam.core.preintegration import (
    corrected,
    imu_factor,
    imu_residual,
    inertial_value,
    inertial_variable,
    predict,
    preintegrate,
    to_inertial,
)
from slam.core.se3 import from_rpy, multiply, so3_exp, so3_log, transpose
from slam.core.strapdown import (
    Alignment,
    ImuBias,
    ImuNoise,
    NavState,
    advance,
    align_at_rest,
    apply_transition,
    linearize,
    unbiased_mean,
)
from slam.core.types import ImuSample, Vec3

GRAVITY: Vec3 = (0.0, 0.0, -9.81)
NOISE = ImuNoise(0.002, 0.02, 1e-4, 1e-3)


def _draw(rnd: random.Random, sigma: float) -> Vec3:
    return rnd.gauss(0, sigma), rnd.gauss(0, sigma), rnd.gauss(0, sigma)


def _state(rnd: random.Random) -> InertialState:
    nav = NavState(so3_exp(_draw(rnd, 1.0)), _draw(rnd, 2.0), _draw(rnd, 1.0))
    return InertialState(nav, ImuBias(_draw(rnd, 0.02), _draw(rnd, 0.1)), GRAVITY)


def _samples(rnd: random.Random, count: int) -> list[ImuSample]:
    out = []
    for k in range(count):
        x, y, z = _draw(rnd, 1.0)
        out.append(ImuSample(k * 0.005, _draw(rnd, 1.0), (x, y, z + 9.81)))
    return out


def _integrate(x: InertialState, samples: list[ImuSample]) -> InertialState:
    nav = x.nav
    for a, b in zip(samples, samples[1:], strict=False):
        rate, force = unbiased_mean(a, b, x.bias)
        nav = advance(nav, rate, force, x.gravity, b.stamp - a.stamp)
    return replace(x, nav=nav)


def _unit(size: int, k: int, value: float) -> Vector:
    return [value if i == k else 0.0 for i in range(size)]


@pytest.fixture
def rnd() -> random.Random:
    return random.Random(5)


# --- strapdown ----------------------------------------------------------------------


def test_a_constant_specific_force_gives_a_parabola() -> None:
    state = NavState(v=(1.0, 0.0, 0.0))
    for _ in range(100):
        state = advance(state, (0.0, 0.0, 0.0), (0.0, 2.0, 9.81), GRAVITY, 0.01)
    assert state.p == pytest.approx((1.0, 1.0, 0.0), abs=1e-12)
    assert state.v == pytest.approx((1.0, 2.0, 0.0), abs=1e-12)


def test_the_transition_is_the_derivative_of_the_integration(rnd: random.Random) -> None:
    x, samples = _state(rnd), _samples(rnd, 41)
    phi: Matrix = [_unit(DIM, k, 1.0) for k in range(DIM)]
    nav = x.nav
    for a, b in zip(samples, samples[1:], strict=False):
        rate, force = unbiased_mean(a, b, x.bias)
        phi = apply_transition(linearize(nav.r, rate, force, 0.005), phi)
        nav = advance(nav, rate, force, x.gravity, 0.005)
    end = _integrate(x, samples)
    h = 1e-5
    for k in range(DIM):
        ahead = minus(_integrate(plus(x, _unit(DIM, k, h)), samples), end)
        behind = minus(_integrate(plus(x, _unit(DIM, k, -h)), samples), end)
        column = [(p - m) / (2 * h) for p, m in zip(ahead, behind, strict=True)]
        assert [row[k] for row in phi] == pytest.approx(column, abs=1e-8)


def test_alignment_finds_tilt_and_gyro_bias_but_not_the_horizontal_accel_bias() -> None:
    r = from_rpy(0.03, -0.05, 0.4)
    up = (r[6], r[7], r[8])

    def rest(accel_bias: Vec3) -> list[ImuSample]:
        force = [9.81 * up[i] + accel_bias[i] for i in range(3)]
        return [ImuSample(0.01 * k, (0.01, -0.02, 0.03), (force[0], force[1], force[2]))
                for k in range(10)]  # fmt: skip

    def tilt(found: Alignment) -> Vec3:
        return so3_log(multiply(transpose(r), found.r))

    exact = align_at_rest(rest((0.0, 0.0, 0.0)), 9.81, yaw=0.4)
    assert tilt(exact) == pytest.approx((0.0, 0.0, 0.0), abs=1e-14)
    assert exact.bias.gyro == pytest.approx((0.01, -0.02, 0.03), abs=1e-15)
    along = align_at_rest(rest((0.2 * up[0], 0.2 * up[1], 0.2 * up[2])), 9.81, yaw=0.4)
    assert tilt(along) == pytest.approx((0.0, 0.0, 0.0), abs=1e-14)
    assert along.bias.accel == pytest.approx([0.2 * u for u in up], abs=1e-14)
    # A horizontal bias b looks like a tilt of b / g.
    across = align_at_rest(rest((0.0, 0.0981, 0.0)), 9.81, yaw=0.4)
    assert abs(tilt(across)[0]) == pytest.approx(0.01, rel=0.01)
    assert max(abs(b) for b in across.bias.accel) < 0.01


# --- preintegration -----------------------------------------------------------------


def test_increments_do_not_depend_on_the_start_state(rnd: random.Random) -> None:
    samples = _samples(rnd, 101)
    bias = ImuBias((0.01, 0.0, -0.01), (0.1, 0.0, 0.05))
    pre = preintegrate(samples, bias, NOISE)
    for _ in range(3):
        x = replace(_state(rnd), bias=bias)
        end = predict(x.nav, pre, bias, GRAVITY)
        assert minus(replace(x, nav=end), _integrate(x, samples)) == pytest.approx(
            [0.0] * DIM, abs=1e-12
        )


def test_covariance_agrees_with_the_filter_and_with_samples(rnd: random.Random) -> None:
    samples = _samples(rnd, 41)
    x = _state(rnd)
    pre = preintegrate(samples, x.bias, NOISE)
    belief = Belief(x, zeros(DIM, DIM))
    for a, b in zip(samples, samples[1:], strict=False):
        belief = propagate(belief, a, b, NOISE)
    # The filter expresses position and velocity in world axes instead of the start frame.
    r = np.array(x.nav.r).reshape(3, 3)
    turn = np.eye(15)
    turn[3:6, 3:6] = turn[6:9, 6:9] = r
    assert np.allclose(turn @ np.array(pre.cov) @ turn.T, np.array(belief.cov)[:15, :15],
                       rtol=1e-9, atol=1e-18)  # fmt: skip
    # The same quantity from noisy samples. The mean of two readings carries the noise.
    white = ImuNoise(0.02, 0.2)
    quiet = preintegrate(samples, x.bias, white)
    exact = InertialState(quiet.increment, x.bias, GRAVITY)
    errors = []
    for _ in range(1500):
        noisy = NavState()
        for a, b in zip(samples, samples[1:], strict=False):
            rate, force = unbiased_mean(a, b, x.bias)
            n, m = _draw(rnd, 0.02 / math.sqrt(0.005)), _draw(rnd, 0.2 / math.sqrt(0.005))
            noisy = advance(noisy, (rate[0] + n[0], rate[1] + n[1], rate[2] + n[2]),
                            (force[0] + m[0], force[1] + m[1], force[2] + m[2]),
                            (0.0, 0.0, 0.0), 0.005)  # fmt: skip
        errors.append(minus(replace(exact, nav=noisy), exact)[:9])
    expected = np.array(quiet.cov)[:9, :9]
    scale = np.sqrt(np.diag(expected))
    assert np.allclose(np.cov(np.array(errors).T) / np.outer(scale, scale),
                       expected / np.outer(scale, scale), atol=0.12)  # fmt: skip


def test_bias_correction_is_first_order(rnd: random.Random) -> None:
    samples = _samples(rnd, 101)
    pre = preintegrate(samples, ImuBias(), NOISE)
    assert corrected(pre, ImuBias()) == pre.increment
    errors = []
    for size in (0.02, 0.01, 0.005):
        bias = ImuBias((size, -size, size), (size, size, -size))
        exact = InertialState(preintegrate(samples, bias, NOISE).increment, bias, GRAVITY)
        errors.append(np.linalg.norm(minus(replace(exact, nav=corrected(pre, bias)), exact)))
    assert math.log2(errors[0] / errors[1]) == pytest.approx(2.0, abs=0.05)
    assert math.log2(errors[1] / errors[2]) == pytest.approx(2.0, abs=0.05)


def test_factor_is_zero_at_the_prediction_and_its_jacobians_are_exact(rnd: random.Random) -> None:
    samples = _samples(rnd, 41)
    pre = preintegrate(samples, ImuBias((0.01, 0.0, 0.0), (0.0, 0.1, 0.0)), NOISE)
    si = _state(rnd)
    sj = replace(si, nav=predict(si.nav, pre, si.bias, GRAVITY))
    assert imu_factor(pre, si.nav, si.bias, sj.nav, sj.bias, GRAVITY)[0] == pytest.approx(
        [0.0] * 15, abs=1e-12
    )
    sj = plus(sj, [rnd.gauss(0, 0.1) for _ in range(DIM)])
    _, *jacobians = imu_factor(pre, si.nav, si.bias, sj.nav, sj.bias, GRAVITY)
    h = 1e-5
    for which, jacobian in enumerate(jacobians):
        for k in range(15):
            ends = []
            for sign in (h, -h):
                pair = [si, sj]
                pair[which] = plus(pair[which], _unit(DIM, k, sign))
                i, j = pair
                ends.append(imu_factor(pre, i.nav, i.bias, j.nav, j.bias, GRAVITY)[0])
            column = [(a - b) / (2 * h) for a, b in zip(*ends, strict=True)]
            assert [row[k] for row in jacobian] == pytest.approx(column, abs=1e-8)


def test_the_residual_needs_a_bias_walk_and_solves_for_the_next_state(rnd: random.Random) -> None:
    samples = _samples(rnd, 21)
    with pytest.raises(ValueError, match="not positive definite"):
        imu_residual(0, 1, preintegrate(samples, ImuBias(), ImuNoise(0.002, 0.02)), GRAVITY)
    x = _state(rnd)
    assert to_inertial(inertial_value(x.nav, x.bias)) == (x.nav, x.bias)
    pre = preintegrate(samples, x.bias, NOISE)
    guess = plus(x, [0.1] * 6 + [0.5] * 3 + [0.0] * 9)
    result = optimize(
        [inertial_variable(x.nav, x.bias, fixed=True), inertial_variable(guess.nav, x.bias)],
        [imu_residual(0, 1, pre, GRAVITY)],
        Options(method="gn"),
    )
    nav, bias = to_inertial(result.state[1])
    expected = replace(x, nav=predict(x.nav, pre, x.bias, GRAVITY))
    assert minus(InertialState(nav, bias, GRAVITY), expected) == pytest.approx(
        [0.0] * DIM, abs=1e-9
    )


# --- error-state filter -------------------------------------------------------------


def _covariance(rnd: random.Random, scale: float) -> Matrix:
    a = [[rnd.gauss(0, scale) for _ in range(DIM)] for _ in range(DIM)]
    return matmul(a, [list(c) for c in zip(*a, strict=True)])


def test_plus_and_minus_are_inverse(rnd: random.Random) -> None:
    x = _state(rnd)
    d = [rnd.gauss(0, 0.5) for _ in range(DIM)]
    assert minus(plus(x, d), x) == pytest.approx(d, abs=1e-12)


def test_square_root_of_a_semidefinite_matrix(rnd: random.Random) -> None:
    full = _covariance(rnd, 0.1)
    low = square_root(full)
    product = matmul(low, [list(c) for c in zip(*low, strict=True)])
    assert np.allclose(product, full, atol=1e-13)
    for known in (0, 7, 17):
        for k in range(DIM):
            full[known][k] = full[k][known] = 0.0
    low = square_root(full)
    assert all(low[r][7] == 0.0 for r in range(DIM))
    assert np.allclose(matmul(low, [list(c) for c in zip(*low, strict=True)]), full, atol=1e-13)


def _position_and_direction(z: Vector, sigma: float):  # type: ignore[no-untyped-def]
    """A nonlinear sensor: the position, and a fixed world point in body axes."""
    target = np.array([1.0, 2.0, 0.5])

    def predicted(x: InertialState) -> np.ndarray:
        r = np.array(x.nav.r).reshape(3, 3)
        return np.concatenate([x.nav.p, r.T @ (target - np.array(x.nav.p))])

    def linear(x: InertialState) -> tuple[np.ndarray, np.ndarray]:
        h = np.zeros((6, DIM))
        for k in range(DIM):
            step = 1e-6
            h[:, k] = (predicted(plus(x, _unit(DIM, k, step)))
                       - predicted(plus(x, _unit(DIM, k, -step)))) / (2 * step)  # fmt: skip
        return np.array(z) - predicted(x), h

    def measure(x: InertialState) -> Information:
        r, h = linear(x)
        return Information((h.T @ h / sigma**2).tolist(), (h.T @ r / sigma**2).tolist())

    return predicted, linear, measure


def test_one_iteration_is_the_textbook_ekf(rnd: random.Random) -> None:
    prior = Belief(_state(rnd), _covariance(rnd, 0.02))
    predicted, linear, measure = _position_and_direction([0.0] * 6, 0.1)
    truth = plus(prior.state, [rnd.gauss(0, 0.05) for _ in range(DIM)])
    _, linear, measure = _position_and_direction(predicted(truth).tolist(), 0.1)
    p = np.array(prior.cov)
    r, h = linear(prior.state)
    gain = p @ h.T @ np.linalg.inv(h @ p @ h.T + 0.01 * np.eye(6))
    delta = gain @ r
    after = (np.eye(DIM) - gain @ h) @ p
    got = iterated_update(prior, measure, iterations=1, tolerance=0.0)
    assert not got.converged and len(got.iterates) == 2
    assert minus(got.belief.state, prior.state) == pytest.approx(delta.tolist(), abs=1e-9)
    expected = reset(after.tolist(), (delta[0], delta[1], delta[2]))
    assert np.allclose(got.belief.cov, expected, atol=1e-9)
    assert got.belief.cov == [list(c) for c in zip(*got.belief.cov, strict=True)]


def test_the_iterated_update_minimizes_the_negative_log_posterior(rnd: random.Random) -> None:
    prior = Belief(_state(rnd), _covariance(rnd, 0.1))
    truth = plus(prior.state, [rnd.gauss(0, 0.4) for _ in range(DIM)])
    z = _position_and_direction([0.0] * 6, 0.1)[0](truth).tolist()
    _, linear, measure = _position_and_direction(z, 0.1)
    got = iterated_update(prior, measure, iterations=50, tolerance=1e-10)
    assert got.converged and len(got.iterates) > 3
    information = spd_inverse(prior.cov)

    def state(d: list[Vector]) -> InertialState:
        return plus(prior.state, d[0])

    # The same cost over the coordinates d of x = prior [+] d, solved by the generic solver
    # with numerical derivatives.
    def measured(d: list[Vector]) -> tuple[Vector, list[Matrix]]:
        h = np.zeros((6, DIM))
        for k in range(DIM):
            ends = [linear(state([[a + b for a, b in zip(d[0], _unit(DIM, k, s), strict=True)]]))[0]
                    for s in (1e-6, -1e-6)]  # fmt: skip
            h[:, k] = (ends[0] - ends[1]) / 2e-6
        return linear(state(d))[0].tolist(), [h.tolist()]

    identity = [_unit(DIM, k, 1.0) for k in range(DIM)]
    result = optimize(
        [Variable([0.0] * DIM, DIM)],
        [
            Residual((0,), information, lambda d: (list(d[0]), [identity])),
            Residual((0,), [[100.0 * v for v in row[:6]] for row in identity[:6]], measured),
        ],
        Options(step_tolerance=1e-10),
    )
    assert minus(got.belief.state, prior.state) == pytest.approx(result.state[0], abs=1e-6)
    # Repeating the update at the minimum keeps its covariance: the last reset is trivial.
    again = iterated_update(prior, measure, iterations=51, tolerance=0.0)
    assert np.allclose(again.belief.cov, got.belief.cov, atol=1e-9)


def test_a_quantity_known_exactly_is_not_corrected(rnd: random.Random) -> None:
    cov = _covariance(rnd, 0.05)
    for known in (9, 15, 16, 17):
        for k in range(DIM):
            cov[known][k] = cov[k][known] = 0.0
    prior = Belief(_state(rnd), cov)
    _, _, measure = _position_and_direction([0.3] * 6, 0.1)
    got = iterated_update(prior, measure, iterations=20, tolerance=1e-9).belief
    assert got.state.gravity == prior.state.gravity
    assert got.state.bias.gyro[0] == prior.state.bias.gyro[0]
    assert all(got.cov[9][k] == 0.0 for k in range(DIM))


def test_gravity_and_biases_become_known_from_positions() -> None:
    """A body that turns and accelerates, observed through its position: the filter finds
    the direction of gravity and both biases, which it starts without knowing."""
    rnd = random.Random(2)
    bias = ImuBias((0.02, -0.01, 0.015), (0.1, -0.05, 0.08))
    gravity = (0.3, -0.2, -9.80)
    truth = InertialState(NavState(), bias, gravity)
    belief = Belief(InertialState(NavState(), ImuBias(), GRAVITY), zeros(DIM, DIM))
    for i in range(9, 18):
        belief.cov[i][i] = 0.05**2 if i < 12 else 0.25
    last: ImuSample | None = None
    for k in range(3001):
        t = 0.01 * k
        rate = (0.8 * math.sin(1.1 * t), 0.7 * math.cos(0.7 * t), 0.5)
        force = (math.sin(t), math.cos(1.3 * t), 9.81 + math.sin(0.6 * t))
        sample = ImuSample(t, (rate[0] + 0.02, rate[1] - 0.01, rate[2] + 0.015),
                           (force[0] + 0.1, force[1] - 0.05, force[2] + 0.08))  # fmt: skip
        if last is not None:
            truth = _integrate(truth, [last, sample])
            belief = propagate(belief, last, sample, NOISE)
        last = sample
        if k % 20 == 0:
            z = [truth.nav.p[i] + rnd.gauss(0, 0.01) for i in range(3)]

            def measure(x: InertialState, z: Vector = z) -> Information:
                info = Information(zeros(DIM, DIM), [0.0] * DIM)
                for i in range(3):
                    info.lam[3 + i][3 + i] = 1e4
                    info.b[3 + i] = 1e4 * (z[i] - x.nav.p[i])
                return info

            belief = iterated_update(belief, measure, iterations=5, tolerance=1e-9).belief
    error = minus(truth, belief.state)
    sigma = [math.sqrt(belief.cov[i][i]) for i in range(DIM)]
    assert all(abs(e) < 4 * s for e, s in zip(error, sigma, strict=True))
    assert max(abs(e) for e in error[9:12]) < 0.003
    assert max(abs(e) for e in error[15:18]) < 0.05


def test_a_measurement_that_is_not_finite_is_reported(rnd: random.Random) -> None:
    prior = Belief(_state(rnd), _covariance(rnd, 0.1))

    def broken(_: InertialState) -> Information:
        return Information([[math.nan] * DIM for _ in range(DIM)], [0.0] * DIM)

    with pytest.raises(ValueError, match="not finite"):
        iterated_update(prior, broken, iterations=1, tolerance=0.0)
