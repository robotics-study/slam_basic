"""Variable elimination as a graph algorithm: fill-in, cost and elimination orders.

Eliminating a variable from a linear Gaussian factor graph takes the rows that contain it,
reduces them by QR and leaves one conditional density of that variable and one new factor on
its neighbors (Dellaert & Kaess, IJRR 2006; Factor Graphs for Robot Perception, 2017). The
conditionals together are the Bayes net, whose matrix is the upper triangular factor R of
A = QR. Which blocks of R are nonzero depends only on the graph and the order, so orders are
compared here without any numbers:

- minimum degree: the variable with the fewest neighbors goes next (Tinney & Walker 1967).
- nested dissection: a separator splits the graph, both halves go first and the separator
  last (George 1973). The halves are found from the positions of the variables.

The order of variables with equal degree or position is that of their indices.
C++ mirror: graph_based/variable_ordering.hpp.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from ..core.least_squares import Matrix, Vector, householder_qr, zeros
from ..core.types import Point

Pair = tuple[int, int]

# Three variables or fewer cannot be split into two halves and a separator.
_SMALLEST_SPLIT = 4


# --- structure ---


@dataclass(frozen=True)
class Elimination:
    fill: list[Pair]  # links that the elimination created, i < j
    columns: list[Pair]  # off-diagonal blocks of L = R^T as (later variable, eliminated one)


@dataclass(frozen=True)
class Cost:
    nnz: int  # scalar entries of the triangular factor
    operations: int  # additions, multiplications, divisions and square roots of Cholesky


def _neighbors(count: int, links: Sequence[Pair]) -> list[set[int]]:
    near: list[set[int]] = [set() for _ in range(count)]
    for i, j in links:
        near[i].add(j)
        near[j].add(i)
    return near


def _remove(near: list[set[int]], v: int) -> tuple[list[int], list[Pair]]:
    """Take v out of the graph and link its neighbors. Returns them and the new links."""
    rest = sorted(near[v])
    fill: list[Pair] = []
    for k, u in enumerate(rest):
        near[u].discard(v)
        for w in rest[k + 1 :]:
            if w not in near[u]:
                near[u].add(w)
                near[w].add(u)
                fill.append((u, w))
    near[v] = set()
    return rest, fill


def eliminate(count: int, links: Sequence[Pair], order: Sequence[int]) -> Elimination:
    """Remove the variables of `order` one at a time from the graph of `count` variables.
    Entries that cancel by coincidence are counted as nonzero."""
    near = _neighbors(count, links)
    fill: list[Pair] = []
    columns: list[Pair] = []
    for v in order:
        rest, added = _remove(near, v)
        columns += [(u, v) for u in rest]
        fill += added
    return Elimination(fill, columns)


def cost(elimination: Elimination, order: Sequence[int], dims: Sequence[int]) -> Cost:
    """A scalar column with k entries including the diagonal takes k^2 operations: one square
    root, k - 1 divisions and k (k - 1) / 2 multiplications and subtractions each."""
    below = {v: 0 for v in order}
    for u, v in elimination.columns:
        below[v] += dims[u]
    nnz = operations = 0
    for v in order:
        for c in range(dims[v]):
            k = dims[v] - c + below[v]
            nnz += k
            operations += k * k
    return Cost(nnz, operations)


# --- orders ---


def minimum_degree(count: int, links: Sequence[Pair]) -> list[int]:
    near = _neighbors(count, links)
    left = list(range(count))
    order: list[int] = []
    while left:
        v = min(left, key=lambda u: (len(near[u]), u))
        left.remove(v)
        order.append(v)
        _remove(near, v)
    return order


def nested_dissection(links: Sequence[Pair], positions: Sequence[Point]) -> list[int]:
    near = _neighbors(len(positions), links)

    def split(part: list[int]) -> list[int]:
        if len(part) < _SMALLEST_SPLIT:
            return part
        spans = [
            max(positions[v][axis] for v in part) - min(positions[v][axis] for v in part)
            for axis in (0, 1)
        ]
        for axis in (0, 1) if spans[0] >= spans[1] else (1, 0):
            cut = sorted(positions[v][axis] for v in part)[len(part) // 2]
            low = [v for v in part if positions[v][axis] < cut]
            if not low:
                continue
            high = [v for v in part if positions[v][axis] >= cut]
            separator = [v for v in high if any(u in near[v] for u in low)]
            rest = [v for v in high if v not in separator]
            return split(low) + split(rest) + separator
        return part

    return split(list(range(len(positions))))


# --- numbers ---


@dataclass(frozen=True)
class Row:
    """One linear factor on scalar variables: coefficients . x = rhs, unit variance."""

    coefficients: dict[int, float]
    rhs: float


@dataclass(frozen=True)
class Conditional:
    """r x_v + sum s_u x_u = d with unit variance, the density p(x_v | parents)."""

    variable: int
    r: float
    parents: dict[int, float]
    d: float

    def mean(self, x: dict[int, float]) -> float:
        value = self.d
        for u, s in self.parents.items():
            value -= s * x[u]
        return value / self.r


def eliminate_variable(rows: Sequence[Row], v: int) -> tuple[Conditional, list[Row]]:
    """Partial QR: reduce the rows that contain v to one conditional and a factor without v."""
    touching = [row for row in rows if v in row.coefficients]
    if not touching:
        raise ValueError(f"variable {v} has no factor")
    keys = [v, *sorted({u for row in touching for u in row.coefficients} - {v})]
    a: Matrix = [[row.coefficients.get(u, 0.0) for u in keys] for row in touching]
    b: Vector = [row.rhs for row in touching]
    # householder_qr needs at least as many rows as columns. Zero rows say nothing.
    missing = max(len(keys) - len(a), 0)
    r, d = householder_qr(a + zeros(missing, len(keys)), b + [0.0] * missing)
    # A reflection may leave a negative diagonal. Flipping a row keeps the factor.
    sign = 1.0 if r[0][0] > 0.0 else -1.0
    conditional = Conditional(
        v, sign * r[0][0], {u: sign * r[0][k] for k, u in enumerate(keys) if k > 0}, sign * d[0]
    )
    left = [row for row in rows if v not in row.coefficients]
    for i in range(1, min(len(keys), len(touching))):
        left.append(Row({u: r[i][k] for k, u in enumerate(keys) if k >= i}, d[i]))
    return conditional, left


def bayes_net(rows: Sequence[Row], order: Sequence[int]) -> list[Conditional]:
    """The conditionals in the order of elimination. Together they are R x = d."""
    left = list(rows)
    out: list[Conditional] = []
    for v in order:
        conditional, left = eliminate_variable(left, v)
        out.append(conditional)
    return out


def back_substitute(net: Sequence[Conditional]) -> dict[int, float]:
    """The maximum of the posterior, from the last variable to the first."""
    x: dict[int, float] = {}
    for conditional in reversed(net):
        x[conditional.variable] = conditional.mean(x)
    return x
