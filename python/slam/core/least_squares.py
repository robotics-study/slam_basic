"""Nonlinear least squares over blocks of variables: Gauss-Newton and
Levenberg-Marquardt on dense or sparse normal equations.

Minimizes F(x) = sum_i w_i * e_i(x)^T Omega_i e_i(x). A variable carries its own
retraction, so that angles are wrapped and rotations stay rotations after an update,
and a Jacobian is taken with respect to the increment of that retraction at zero.
Every step solves H d = -b with H = sum w J^T Omega J and b = sum w J^T Omega e.
The module knows nothing about poses, landmarks or any estimator.

Every elimination is written out instead of calling a library decomposition: the
order of the floating-point operations is what makes Python and C++ agree bit for bit.
Sums run in ascending index order and start at 0.0. C++ mirror: core/least_squares.hpp.

References: Levenberg, Quart. Appl. Math. 2(2), 1944; Marquardt, SIAM J. 11(2), 1963;
Triggs et al., Bundle Adjustment - A Modern Synthesis, 2000 (weights, gauge, elimination).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Literal

Vector = list[float]
Matrix = list[list[float]]

Method = Literal["gn", "lm"]
Linear = Literal["sparse", "dense"]
Damping = Literal["diagonal", "identity"]
Status = Literal["converged", "max_iterations", "singular", "diverged"]

# A pivot below this fraction of the original diagonal entry is rounding noise of a
# singular matrix (a graph with a free gauge), not information.
PIVOT_TOLERANCE = 1e-12
# Beyond this damping the step is zero to working precision.
LAMBDA_MAX = 1e16

# weights(k, chi2) -> one scalar per residual, asked before the k-th linearization.
WeightFn = Callable[[int, list[float]], list[float]]


def add(value: Vector, delta: Vector) -> Vector:
    """The retraction of a vector space."""
    return [value[i] + delta[i] for i in range(len(value))]


@dataclass(frozen=True)
class Variable:
    """One block of unknowns. `dim` is the size of its increment, which differs from
    len(value) when the value is over-parametrized (a rotation matrix, for instance)."""

    value: Vector
    dim: int
    retract: Callable[[Vector, Vector], Vector] = add
    fixed: bool = False


@dataclass(frozen=True)
class Residual:
    """One error term. `evaluate` receives the values of `keys` in that order and
    returns e and one Jacobian de/ddelta (rows x dim) per key."""

    keys: tuple[int, ...]
    information: Matrix
    evaluate: Callable[[list[Vector]], tuple[Vector, list[Matrix]]]


@dataclass(frozen=True)
class Options:
    method: Method = "lm"
    linear: Linear = "sparse"
    max_iterations: int = 50
    step_tolerance: float = 1e-8
    lambda_init: float = 1e-4
    lambda_up: float = 10.0
    lambda_down: float = 10.0
    damping: Damping = "diagonal"
    order: list[int] | None = None  # elimination order of the free variables

    def __post_init__(self) -> None:
        if self.max_iterations < 0 or not self.step_tolerance > 0.0:
            raise ValueError("least squares: max_iterations >= 0 and step_tolerance > 0 required")
        if not (self.lambda_init > 0.0 and self.lambda_up > 1.0 and self.lambda_down >= 1.0):
            raise ValueError(
                "least squares: lambda_init > 0, lambda_up > 1 and lambda_down >= 1 required"
            )


@dataclass(frozen=True)
class Iteration:
    """One tried step. A rejected step leaves `state`, `cost` and `chi2` unchanged."""

    state: list[Vector]
    cost: float  # sum w_i chi2_i at `state`, with the weights of this step
    trial_cost: float
    chi2: list[float]  # e^T Omega e per residual at `state`, unweighted
    weights: list[float]
    step_norm: float
    lam: float
    accepted: bool
    nnz: int  # scalar entries of the Cholesky factor


@dataclass(frozen=True)
class Result:
    state: list[Vector]
    history: list[Iteration]  # history[0] is the initial state
    status: Status


# --- dense linear algebra ---


def zeros(rows: int, cols: int) -> Matrix:
    return [[0.0] * cols for _ in range(rows)]


def cholesky(a: Matrix, reference: Vector | None = None) -> Matrix | None:
    """Lower L with L L^T = a, or None when a is not positive definite. Only the lower
    triangle of `a` is read. `reference` is the diagonal that pivots are compared with
    (default: the diagonal of `a`)."""
    n = len(a)
    low = zeros(n, n)
    for i in range(n):
        for j in range(i + 1):
            s = a[i][j]
            for k in range(j):
                s -= low[i][k] * low[j][k]
            if i == j:
                scale = a[i][i] if reference is None else reference[i]
                if not (s > PIVOT_TOLERANCE * scale and s > 0.0):
                    return None
                low[i][i] = math.sqrt(s)
            else:
                low[i][j] = s / low[j][j]
    return low


def solve_lower(low: Matrix, rhs: Vector) -> Vector:
    """Forward substitution: L y = rhs."""
    y: Vector = []
    for i in range(len(low)):
        s = rhs[i]
        for k in range(i):
            s -= low[i][k] * y[k]
        y.append(s / low[i][i])
    return y


def solve_lower_transposed(low: Matrix, rhs: Vector) -> Vector:
    """Back substitution: L^T x = rhs."""
    n = len(low)
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = rhs[i]
        for k in range(i + 1, n):
            s -= low[k][i] * x[k]
        x[i] = s / low[i][i]
    return x


def solve_cholesky(low: Matrix, rhs: Vector) -> Vector:
    """Solve L L^T x = rhs."""
    return solve_lower_transposed(low, solve_lower(low, rhs))


def householder_qr(a: Matrix, b: Vector) -> tuple[Matrix, Vector]:
    """Reduce a (m x n, m >= n) to the n x n upper triangle R by reflections and apply
    the same reflections to b. Returns (R, Q^T b); entries n.. of Q^T b are the part of b
    that no x can reach, so their norm is the residual norm of min |a x - b|."""
    m, n = len(a), len(a[0])
    r = [row[:] for row in a]
    qtb = b[:]
    for k in range(n):
        s = 0.0
        for i in range(k, m):
            s += r[i][k] * r[i][k]
        norm = math.sqrt(s)
        if norm == 0.0:
            continue
        # The sign avoids subtracting nearly equal numbers in v[0].
        alpha = -norm if r[k][k] >= 0.0 else norm
        v = [r[i][k] for i in range(k, m)]
        v[0] -= alpha
        vv = 0.0
        for x in v:
            vv += x * x
        for j in range(k, n):
            dot = 0.0
            for i in range(k, m):
                dot += v[i - k] * r[i][j]
            f = 2.0 * dot / vv
            for i in range(k, m):
                r[i][j] -= f * v[i - k]
        dot = 0.0
        for i in range(k, m):
            dot += v[i - k] * qtb[i]
        f = 2.0 * dot / vv
        for i in range(k, m):
            qtb[i] -= f * v[i - k]
    upper = zeros(n, n)
    for i in range(n):
        for j in range(i, n):
            upper[i][j] = r[i][j]
    return upper, qtb


def solve_upper(upper: Matrix, rhs: Vector) -> Vector:
    """Back substitution with an upper triangle: R x = rhs."""
    n = len(upper)
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = rhs[i]
        for k in range(i + 1, n):
            s -= upper[i][k] * x[k]
        x[i] = s / upper[i][i]
    return x


# --- normal equations ---


@dataclass
class System:
    """H and b in blocks, indexed by variable. Fixed variables have no blocks."""

    dims: list[int]
    free: list[int]
    b: list[Vector]
    blocks: dict[tuple[int, int], Matrix] = field(default_factory=dict)  # keys i <= j

    def h(self, i: int, j: int) -> Matrix:
        if i <= j:
            block = self.blocks.get((i, j))
            return zeros(self.dims[i], self.dims[j]) if block is None else block
        return [list(col) for col in zip(*self.h(j, i), strict=True)]

    def pairs(self) -> list[tuple[int, int]]:
        """Pairs i < j joined by a block, ascending."""
        return sorted(key for key in self.blocks if key[0] < key[1])

    def dense(self, order: list[int] | None = None) -> tuple[Matrix, Vector]:
        """H and b as one matrix and one vector, variables arranged in `order`."""
        order = check_order(self, order)
        size = 0
        offset: dict[int, int] = {}
        for v in order:
            offset[v] = size
            size += self.dims[v]
        h = zeros(size, size)
        b = [0.0] * size
        for v in order:
            for r in range(self.dims[v]):
                b[offset[v] + r] = self.b[v][r]
        for (i, j), block in self.blocks.items():
            for r in range(self.dims[i]):
                for c in range(self.dims[j]):
                    h[offset[i] + r][offset[j] + c] = block[r][c]
                    if i != j:
                        h[offset[j] + c][offset[i] + r] = block[r][c]
        return h, b


def check_order(system: System, order: list[int] | None) -> list[int]:
    if order is None:
        return system.free
    if sorted(order) != system.free:
        raise ValueError("least squares: order must list every free variable once")
    return order


Evaluation = tuple[Vector, list[Matrix]]


def _evaluate(residuals: list[Residual], state: list[Vector]) -> list[Evaluation]:
    return [res.evaluate([state[k] for k in res.keys]) for res in residuals]


def _chi2(residuals: list[Residual], evals: list[Evaluation]) -> list[float]:
    out: list[float] = []
    for res, (e, _) in zip(residuals, evals, strict=True):
        s = 0.0
        for r in range(len(e)):
            oe = 0.0
            for c in range(len(e)):
                oe += res.information[r][c] * e[c]
            s += e[r] * oe
        out.append(s)
    return out


def _assemble(
    variables: list[Variable],
    residuals: list[Residual],
    evals: list[Evaluation],
    weights: list[float],
) -> System:
    dims = [v.dim for v in variables]
    free = [i for i, v in enumerate(variables) if not v.fixed]
    system = System(dims, free, [[0.0] * d for d in dims])
    for v in free:
        system.blocks[(v, v)] = zeros(dims[v], dims[v])
    for res, (e, jacobians), w in zip(residuals, evals, weights, strict=True):
        rows = len(e)
        active = [a for a in range(len(res.keys)) if not variables[res.keys[a]].fixed]
        for a in active:
            i = res.keys[a]
            # O = Omega J_i, so that J_i^T Omega = O^T (Omega is symmetric).
            oj = zeros(rows, dims[i])
            for r in range(rows):
                for c in range(dims[i]):
                    s = 0.0
                    for k in range(rows):
                        s += res.information[r][k] * jacobians[a][k][c]
                    oj[r][c] = s
            for c in range(dims[i]):
                s = 0.0
                for r in range(rows):
                    s += oj[r][c] * e[r]
                system.b[i][c] += w * s
            for other in active:
                j = res.keys[other]
                if j < i:
                    continue
                block = system.blocks.get((i, j))
                if block is None:
                    block = system.blocks[(i, j)] = zeros(dims[i], dims[j])
                for c in range(dims[i]):
                    for d in range(dims[j]):
                        s = 0.0
                        for r in range(rows):
                            s += oj[r][c] * jacobians[other][r][d]
                        block[c][d] += w * s
    return system


def _check_problem(variables: list[Variable], residuals: list[Residual]) -> None:
    for res in residuals:
        if len(set(res.keys)) != len(res.keys):
            raise ValueError("least squares: a residual must not repeat a variable")
        if any(k < 0 or k >= len(variables) for k in res.keys):
            raise ValueError("least squares: residual refers to an unknown variable")


def build_system(
    variables: list[Variable],
    residuals: list[Residual],
    state: list[Vector],
    weights: list[float] | None = None,
) -> System:
    """Linearize every residual at `state` and sum the normal equations."""
    _check_problem(variables, residuals)
    w = [1.0] * len(residuals) if weights is None else weights
    return _assemble(variables, residuals, _evaluate(residuals, state), w)


# --- sparse factorization ---


@dataclass(frozen=True)
class BlockCholesky:
    """L of the permuted H. Column k belongs to variable order[k]; `columns[k]` lists
    the nonzero blocks below the diagonal as (row position, block), ascending."""

    dims: list[int]
    order: list[int]
    diagonal: list[Matrix]
    columns: list[list[tuple[int, Matrix]]]
    nnz: int
    fill: list[tuple[int, int]]  # variable pairs i < j that elimination connected

    def solve(self, rhs: list[Vector]) -> list[Vector]:
        """Solve H x = rhs. Both sides are indexed by variable; fixed ones get zeros."""
        y = [rhs[v][:] for v in self.order]
        for k in range(len(self.order)):
            y[k] = solve_lower(self.diagonal[k], y[k])
            for row, block in self.columns[k]:
                for r in range(len(block)):
                    s = 0.0
                    for c in range(len(y[k])):
                        s += block[r][c] * y[k][c]
                    y[row][r] -= s
        for k in range(len(self.order) - 1, -1, -1):
            for row, block in self.columns[k]:
                for c in range(len(y[k])):
                    s = 0.0
                    for r in range(len(block)):
                        s += block[r][c] * y[row][r]
                    y[k][c] -= s
            y[k] = solve_lower_transposed(self.diagonal[k], y[k])
        out = [[0.0] * d for d in self.dims]
        for k, v in enumerate(self.order):
            out[v] = y[k]
        return out

    def covariance(self, i: int, j: int) -> Matrix:
        """Block (i, j) of the inverse of H."""
        out = zeros(self.dims[i], self.dims[j])
        for c in range(self.dims[j]):
            rhs = [[0.0] * d for d in self.dims]
            rhs[j][c] = 1.0
            x = self.solve(rhs)[i]
            for r in range(self.dims[i]):
                out[r][c] = x[r]
        return out


def _damped(value: float, lam: float, damping: Damping) -> float:
    return value + lam * value if damping == "diagonal" else value + lam


def factorize(
    system: System,
    order: list[int] | None = None,
    lam: float = 0.0,
    damping: Damping = "diagonal",
) -> BlockCholesky | None:
    """Eliminate the variables one at a time in `order`. Removing a variable connects all
    its remaining neighbours, which is where fill-in comes from. None when H (plus the
    damping) is not positive definite."""
    order = check_order(system, order)
    dims = system.dims
    position = {v: k for k, v in enumerate(order)}
    work: list[dict[int, Matrix]] = [{} for _ in order]
    diagonal: list[Matrix] = []
    reference: list[Vector] = []
    for v in order:
        block = [row[:] for row in system.h(v, v)]
        for r in range(dims[v]):
            block[r][r] = _damped(block[r][r], lam, damping)
        diagonal.append(block)
        reference.append([block[r][r] for r in range(dims[v])])
    for i, j in system.pairs():
        col, row = (i, j) if position[i] < position[j] else (j, i)
        work[position[col]][position[row]] = [r[:] for r in system.h(row, col)]

    columns: list[list[tuple[int, Matrix]]] = []
    fill: list[tuple[int, int]] = []
    nnz = 0
    for k, v in enumerate(order):
        low = cholesky(diagonal[k], reference[k])
        if low is None:
            return None
        diagonal[k] = low
        nnz += dims[v] * (dims[v] + 1) // 2
        # L_ik = A_ik L_kk^-T is a forward substitution on each row of A_ik.
        column = [(row, [solve_lower(low, r) for r in work[k][row]]) for row in sorted(work[k])]
        columns.append(column)
        for a, (row_a, block_a) in enumerate(column):
            nnz += len(block_a) * dims[v]
            for row_b, block_b in column[a:]:
                if row_a == row_b:
                    target = diagonal[row_a]
                else:
                    found = work[row_a].get(row_b)
                    if found is None:
                        found = work[row_a][row_b] = zeros(len(block_b), len(block_a))
                        i, j = order[row_a], order[row_b]
                        fill.append((i, j) if i < j else (j, i))
                    target = found
                for r in range(len(block_b)):
                    for c in range(len(block_a)):
                        s = 0.0
                        for m in range(dims[v]):
                            s += block_b[r][m] * block_a[c][m]
                        target[r][c] -= s
    return BlockCholesky(dims, list(order), diagonal, columns, nnz, fill)


# --- iteration ---


def _solve_step(system: System, options: Options, lam: float) -> tuple[list[Vector], int] | None:
    """The increment of every variable and the size of the factor."""
    if options.linear == "sparse":
        factor = factorize(system, options.order, lam, options.damping)
        if factor is None:
            return None
        return factor.solve([[-x for x in block] for block in system.b]), factor.nnz
    order = check_order(system, options.order)
    h, b = system.dense(order)
    for r in range(len(h)):
        h[r][r] = _damped(h[r][r], lam, options.damping)
    low = cholesky(h)
    if low is None:
        return None
    flat = solve_cholesky(low, [-x for x in b])
    step = [[0.0] * d for d in system.dims]
    at = 0
    for v in order:
        step[v] = flat[at : at + system.dims[v]]
        at += system.dims[v]
    return step, len(h) * (len(h) + 1) // 2


def _weighted(weights: list[float], chi2: list[float]) -> float:
    s = 0.0
    for w, c in zip(weights, chi2, strict=True):
        s += w * c
    return s


def optimize(
    variables: list[Variable],
    residuals: list[Residual],
    options: Options | None = None,
    weights: WeightFn | None = None,
) -> Result:
    """Iterate from the values stored in `variables`.

    Gauss-Newton takes every finite step. Levenberg-Marquardt takes a step only if it
    lowers the cost under the weights the step was computed with, and otherwise raises
    lambda and solves again without linearizing. For weights w = rho'(chi2) of a concave
    loss rho, a decrease of that cost implies a decrease of sum rho(chi2)."""
    opt = Options() if options is None else options
    _check_problem(variables, residuals)
    damped = opt.method == "lm"

    def weights_at(k: int, chi2: list[float]) -> list[float]:
        if weights is None:
            return [1.0] * len(chi2)
        w = weights(k, chi2)
        if len(w) != len(chi2):
            raise ValueError("least squares: weights must return one value per residual")
        return w

    state = [v.value[:] for v in variables]
    evals = _evaluate(residuals, state)
    chi2 = _chi2(residuals, evals)
    linearizations = 0
    w = weights_at(linearizations, chi2)
    cost = _weighted(w, chi2)
    lam = opt.lambda_init if damped else 0.0
    history = [Iteration(state, cost, cost, chi2, w, 0.0, lam, True, 0)]
    system = _assemble(variables, residuals, evals, w)

    for _ in range(opt.max_iterations):
        solved = _solve_step(system, opt, lam)
        if solved is None:
            lam *= opt.lambda_up
            if not damped or lam > LAMBDA_MAX:
                return Result(state, history, "singular")
            continue
        step, nnz = solved
        s = 0.0
        for block in step:
            for x in block:
                s += x * x
        step_norm = math.sqrt(s)
        if not math.isfinite(step_norm):
            return Result(state, history, "diverged")

        trial = [
            state[i] if v.fixed else v.retract(state[i], step[i]) for i, v in enumerate(variables)
        ]
        trial_evals = _evaluate(residuals, trial)
        trial_chi2 = _chi2(residuals, trial_evals)
        trial_cost = _weighted(w, trial_chi2)
        finite = math.isfinite(trial_cost)
        accepted = finite and (not damped or trial_cost < cost)
        if accepted:
            state, chi2, cost = trial, trial_chi2, trial_cost
        history.append(
            Iteration(state, cost, trial_cost, chi2, w, step_norm, lam, accepted, nnz)
        )
        if not damped and not finite:
            return Result(state, history, "diverged")
        if step_norm < opt.step_tolerance:
            return Result(state, history, "converged")
        if not accepted:
            lam *= opt.lambda_up
            if lam > LAMBDA_MAX:
                return Result(state, history, "diverged")
            continue
        if damped:
            lam /= opt.lambda_down
        linearizations += 1
        w = weights_at(linearizations, chi2)
        cost = _weighted(w, chi2)
        system = _assemble(variables, residuals, trial_evals, w)
    return Result(state, history, "max_iterations")
