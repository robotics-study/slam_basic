"""core.least_squares - normal equations, factorization, Gauss-Newton and LM.

The checks are closed forms and identities (normal equations hold, L L^T = P H P^T, the
inverse has the right blocks, one step solves a linear problem, atan2 is recovered on
the circle). The pinned doubles at the end are identical in cpp/tests/test_least_squares.cpp.
"""

import math

import pytest

from slam.core.least_squares import (
    Matrix,
    Options,
    Residual,
    Variable,
    Vector,
    build_system,
    cholesky,
    factorize,
    householder_qr,
    optimize,
    solve_cholesky,
    solve_upper,
    zeros,
)


def _identity(n: int) -> Matrix:
    return [[1.0 if r == c else 0.0 for c in range(n)] for r in range(n)]


def _linear(keys: tuple[int, ...], jacobians: list[Matrix], z: Vector, info: Matrix) -> Residual:
    """e = sum J_k x_k - z."""

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        e = [-x for x in z]
        for jac, value in zip(jacobians, values, strict=True):
            for r in range(len(z)):
                for c in range(len(value)):
                    e[r] += jac[r][c] * value[c]
        return e, jacobians

    return Residual(keys, info, evaluate)


def _mixed_problem(fixed: int | None = None) -> tuple[list[Variable], list[Residual]]:
    """Blocks of size 3, 2, 1, 2 in a ring, entries that are exact in binary."""
    dims = [3, 2, 1, 2]
    variables = [Variable([0.0] * d, d, fixed=i == fixed) for i, d in enumerate(dims)]
    residuals = [
        _linear((i,), [_identity(d)], [0.5] * d, _identity(d)) for i, d in enumerate(dims)
    ]
    for n, (i, j) in enumerate([(0, 1), (1, 2), (3, 2), (3, 0)]):
        jacobians = [
            [[((7 * n + 3 * r + 5 * c + 11 * a) % 13 - 6) / 8.0 for c in range(dims[k])]
             for r in range(2)]
            for a, k in enumerate((i, j))
        ]
        residuals.append(_linear((i, j), jacobians, [1.0 + n, -0.25 * n], [[4.0, 1.0], [1.0, 2.0]]))
    return variables, residuals


def _curve(x0: float) -> tuple[list[Variable], list[Residual]]:
    """e = atan(x): Gauss-Newton is Newton's root finding, which diverges for |x| > 1.3917."""

    def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        x = values[0][0]
        return [math.atan2(x, 1.0)], [[[1.0 / (1.0 + x * x)]]]

    return [Variable([x0], 1)], [Residual((0,), [[1.0]], evaluate)]


def test_dense_cholesky_and_qr_solve_the_same_least_squares_problem() -> None:
    a = [[1.0, 2.0], [3.0, -1.0], [0.5, 4.0]]
    b = [1.0, 2.0, 3.0]
    ata = [[sum(row[i] * row[j] for row in a) for j in range(2)] for i in range(2)]
    atb = [sum(row[i] * y for row, y in zip(a, b, strict=True)) for i in range(2)]
    low = cholesky(ata)
    assert low is not None
    r, qtb = householder_qr(a, b)
    assert solve_cholesky(low, atb) == pytest.approx(solve_upper(r, qtb[:2]), abs=1e-14)
    # R equals L^T up to the signs of its rows, and the tail of Q^T b is the residual norm.
    for i in range(2):
        for j in range(i, 2):
            assert abs(r[i][j]) == pytest.approx(abs(low[j][i]))
    x = solve_upper(r, qtb)
    res = [y - row[0] * x[0] - row[1] * x[1] for row, y in zip(a, b, strict=True)]
    assert abs(qtb[2]) == pytest.approx(math.sqrt(sum(v * v for v in res)))


def test_qr_survives_a_condition_number_that_the_normal_equations_lose() -> None:
    """Laeuchli's matrix: 1 + eps^2 rounds to 1, so A^T A is singular in doubles."""
    eps = 1e-8
    a = [[1.0, 1.0], [eps, 0.0], [0.0, eps]]
    assert cholesky([[1.0 + eps * eps, 1.0], [1.0, 1.0 + eps * eps]]) is None
    r, qtb = householder_qr(a, [2.0, eps, eps])
    assert solve_upper(r, qtb) == pytest.approx([1.0, 1.0], abs=1e-7)


def test_qr_skips_a_zero_column() -> None:
    r, qtb = householder_qr([[0.0, 3.0], [0.0, 4.0]], [1.0, 2.0])
    assert r == [[0.0, 3.0], [0.0, -4.0]] and qtb == [1.0, -2.0]


def test_system_blocks_match_the_definition() -> None:
    variables, residuals = _mixed_problem()
    state = [v.value for v in variables]
    system = build_system(variables, residuals, state)
    assert system.pairs() == [(0, 1), (0, 3), (1, 2), (2, 3)]
    assert system.h(0, 2) == zeros(3, 1)
    assert system.h(1, 0) == [list(c) for c in zip(*system.h(0, 1), strict=True)]
    h, b = system.dense()
    assert all(h[r][c] == h[c][r] for r in range(8) for c in range(8) if abs(r - c) > 2)
    # b is half the gradient of the cost: compare with central differences (exact up to rounding).
    offset = 0
    for i, v in enumerate(variables):
        for c in range(v.dim):
            costs = []
            for sign in (1.0, -1.0):
                moved = [s[:] for s in state]
                moved[i][c] += sign * 0.5
                start = [Variable(m, w.dim) for m, w in zip(moved, variables, strict=True)]
                costs.append(optimize(start, residuals, Options(max_iterations=0)).history[0].cost)
            assert b[offset] == pytest.approx((costs[0] - costs[1]) / 2.0, abs=1e-12)
            offset += 1


@pytest.mark.parametrize("order", [None, [2, 0, 3, 1], [3, 2, 1, 0]])
def test_block_factor_reproduces_the_permuted_matrix_and_its_inverse(order) -> None:
    variables, residuals = _mixed_problem()
    system = build_system(variables, residuals, [v.value for v in variables])
    factor = factorize(system, order)
    assert factor is not None
    h, _ = system.dense(order)
    n = len(h)
    at, offset = 0, []
    for v in factor.order:
        offset.append(at)
        at += system.dims[v]
    low = zeros(n, n)
    for k in range(4):
        for row, block in [(k, factor.diagonal[k]), *factor.columns[k]]:
            for r, line in enumerate(block):
                for c, x in enumerate(line):
                    low[offset[row] + r][offset[k] + c] = x
    for r in range(n):
        for c in range(n):
            assert sum(low[r][m] * low[c][m] for m in range(n)) == pytest.approx(h[r][c], abs=1e-12)
    # H * H^-1 = I, block by block.
    for i in range(4):
        for j in range(4):
            acc = zeros(system.dims[i], system.dims[j])
            for k in range(4):
                hk, ck = system.h(i, k), factor.covariance(k, j)
                for r in range(system.dims[i]):
                    for c in range(system.dims[j]):
                        acc[r][c] += sum(hk[r][m] * ck[m][c] for m in range(system.dims[k]))
            expect = _identity(system.dims[i]) if i == j else zeros(system.dims[i], system.dims[j])
            for row, want in zip(acc, expect, strict=True):
                assert row == pytest.approx(want, abs=1e-12)


def test_fill_in_depends_on_the_elimination_order() -> None:
    """In a star, eliminating the hub first joins all leaves; eliminating it last adds nothing."""
    variables = [Variable([0.0], 1) for _ in range(5)]
    one = [[1.0]]
    residuals = [_linear((i,), [one], [0.0], one) for i in range(5)]
    residuals += [_linear((0, i), [[[-1.0]], one], [1.0], one) for i in range(1, 5)]
    system = build_system(variables, residuals, [v.value for v in variables])
    hub_first, hub_last = factorize(system), factorize(system, [1, 2, 3, 4, 0])
    assert hub_first is not None and hub_last is not None
    assert (hub_first.nnz, len(hub_first.fill)) == (15, 6)
    assert (hub_last.nnz, hub_last.fill) == (9, [])
    assert (1, 2) in hub_first.fill


@pytest.mark.parametrize("linear", ["sparse", "dense"])
def test_one_gauss_newton_step_solves_a_linear_problem(linear) -> None:
    variables, residuals = _mixed_problem(fixed=1)
    result = optimize(variables, residuals, Options(method="gn", linear=linear, order=[3, 0, 2]))
    assert result.status == "converged" and len(result.history) == 3
    assert result.state[1] == [0.0, 0.0]
    system = build_system(variables, residuals, result.state)
    for v in system.free:
        assert system.b[v] == pytest.approx([0.0] * system.dims[v], abs=1e-12)


def test_lm_converges_where_gauss_newton_diverges() -> None:
    inside = optimize(*_curve(1.0), Options(method="gn"))
    assert inside.status == "converged" and inside.state[0][0] == pytest.approx(0.0, abs=1e-9)
    xs = [it.state[0][0] for it in inside.history]
    assert xs[1] == pytest.approx(1.0 - math.pi / 2.0)  # x - (1 + x^2) atan x
    outside = optimize(*_curve(1.5), Options(method="gn"))
    # The iterates grow until 1 / (1 + x^2)^2 underflows, which leaves H = 0.
    assert outside.status == "singular" and abs(outside.state[0][0]) > 1e6
    damped = optimize(*_curve(1.5), Options(method="lm"))
    assert damped.status == "converged" and abs(damped.state[0][0]) < 1e-8
    costs = [it.cost for it in damped.history]
    assert all(b <= a for a, b in zip(costs, costs[1:], strict=False))
    assert not all(it.accepted for it in damped.history)
    for before, it in zip(damped.history, damped.history[1:], strict=False):
        if not it.accepted:
            assert it.state == before.state and it.trial_cost >= it.cost


def test_large_damping_gives_a_short_gradient_step() -> None:
    """(H + lam I) d = -b tends to d = -b / lam."""
    variables, residuals = _mixed_problem()
    lam = 1e9
    options = Options(damping="identity", lambda_init=lam, max_iterations=1)
    result = optimize(variables, residuals, options)
    system = build_system(variables, residuals, [v.value for v in variables])
    for v in system.free:
        for x, g in zip(result.state[v], system.b[v], strict=True):
            assert x * lam == pytest.approx(-g, rel=1e-6, abs=1e-6)


def test_free_gauge_is_singular_for_gauss_newton_and_untouched_by_lm() -> None:
    one = [[1.0]]
    variables = [Variable([0.0], 1), Variable([5.0], 1)]
    residuals = [_linear((0, 1), [[[-1.0]], one], [1.0], one)]
    assert optimize(variables, residuals, Options(method="gn")).status == "singular"
    damped = optimize(variables, residuals)
    assert damped.state[1][0] - damped.state[0][0] == pytest.approx(1.0)
    # A variable without any residual stays singular under diagonal damping.
    assert optimize([*variables, Variable([0.0], 1)], residuals).status == "singular"
    assert optimize(variables, residuals, Options(method="gn", linear="dense")).status == "singular"


def test_increment_smaller_than_the_value_on_the_circle() -> None:
    """A rotation stored as (cos, sin) with a scalar increment. The minimum over SO(2) of
    sum |p - R q|^2 is atan2(num, den), and the value stays on the circle."""
    qs = [(1.0, 0.0), (0.0, 2.0), (-1.0, 0.5)]
    ps = [(0.7, 0.75), (-1.3, 1.45), (-1.05, -0.3)]

    def turn(value: Vector, delta: Vector) -> Vector:
        c, s = math.cos(delta[0]), math.sin(delta[0])
        return [value[0] * c - value[1] * s, value[1] * c + value[0] * s]

    def point(q: tuple[float, float], p: tuple[float, float]) -> Residual:
        def evaluate(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
            c, s = values[0]
            x, y = c * q[0] - s * q[1], s * q[0] + c * q[1]
            return [p[0] - x, p[1] - y], [[[y], [-x]]]

        return Residual((0,), _identity(2), evaluate)

    pairs = list(zip(qs, ps, strict=True))
    result = optimize([Variable([1.0, 0.0], 1, turn)], [point(q, p) for q, p in pairs])
    num = sum(q[0] * p[1] - q[1] * p[0] for q, p in pairs)
    den = sum(q[0] * p[0] + q[1] * p[1] for q, p in pairs)
    c, s = result.state[0]
    assert result.status == "converged"
    assert math.atan2(s, c) == pytest.approx(math.atan2(num, den), abs=1e-8)
    assert c * c + s * s == pytest.approx(1.0, abs=1e-14)


def test_weights_are_recomputed_before_each_linearization() -> None:
    """Iteratively reweighted least squares with the Huber weight on a location problem.
    For z = (0, 0, 9) and k = 1 the minimum satisfies 2 x = 1, so x = 0.5."""
    one = [[1.0]]
    residuals = [_linear((0,), [one], [z], one) for z in (0.0, 0.0, 9.0)]
    calls: list[int] = []

    def huber(k: int, chi2: list[float]) -> list[float]:
        calls.append(k)
        return [1.0 if s <= 1.0 else 1.0 / math.sqrt(s) for s in chi2]

    result = optimize([Variable([3.0], 1)], residuals, Options(method="gn"), huber)
    assert result.status == "converged"
    assert result.state[0][0] == pytest.approx(0.5, abs=1e-7)
    # One linearization per accepted step; the last step only confirms convergence.
    assert calls == list(range(len(result.history) - 1))
    assert result.history[-1].weights[2] == pytest.approx(1.0 / 8.5, abs=1e-6)


def test_non_finite_values_end_the_iteration() -> None:
    def explode(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        x = values[0][0]
        return [1.0 if x == 0.0 else math.inf], [[[1.0]]]

    def steep(values: list[Vector]) -> tuple[Vector, list[Matrix]]:
        return [1e200], [[[1e-150]]]

    start = [Variable([0.0], 1)]
    one = [[1.0]]
    blown = optimize(start, [Residual((0,), one, explode)], Options(method="gn"))
    assert blown.status == "diverged" and blown.state == [[0.0]]
    # LM rejects it until the step falls below the tolerance.
    held = optimize(start, [Residual((0,), one, explode)])
    assert held.state == [[0.0]] and not held.history[-1].accepted
    stuck = optimize(start, [Residual((0,), one, explode)], Options(step_tolerance=1e-30))
    assert stuck.status == "diverged"
    assert optimize(start, [Residual((0,), one, steep)], Options(method="gn")).status == "diverged"


def test_ill_formed_problems_are_rejected() -> None:
    variables, residuals = _mixed_problem()
    state = [v.value for v in variables]
    one = [[1.0]]
    for keys in ((0, 0), (0, 7)):
        with pytest.raises(ValueError, match="variable"):
            build_system(variables, [_linear(keys, [one, one], [0.0], one)], state)
    with pytest.raises(ValueError, match="order"):
        factorize(build_system(variables, residuals, state), [0, 1])
    with pytest.raises(ValueError, match="one value per residual"):
        optimize(variables, residuals, weights=lambda k, chi2: [1.0])
    with pytest.raises(ValueError, match="max_iterations"):
        Options(max_iterations=-1)
    with pytest.raises(ValueError, match="lambda_init"):
        Options(lambda_init=0.0)


def test_pinned_doubles_shared_with_cpp() -> None:
    variables, residuals = _mixed_problem()
    result = optimize(
        variables,
        residuals,
        Options(order=[2, 0, 3, 1], max_iterations=3, lambda_init=0.5),
        lambda k, chi2: [1.0 / (1.0 + s) for s in chi2],
    )
    assert PIN_STATE == [x for block in result.state for x in block]
    assert [it.cost for it in result.history] == PIN_COST
    assert [it.nnz for it in result.history] == PIN_NNZ


PIN_STATE = [
    -0.580987484832435, 0.7694871929244343, 0.3411600953611416, 0.7528744631542391,
    0.6750162100213749, 0.6797386399464166, 0.3447893697007335, 0.2954626274277271,
]  # fmt: skip
PIN_COST = [4.987605067483733, 3.3426440269040394, 3.736557628607332, 3.933989297756561]
PIN_NNZ = [0, 33, 33, 33]
