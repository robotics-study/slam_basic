"""variable_ordering tests: elimination against its graph theory and against real factors."""

from __future__ import annotations

import numpy as np
import pytest
from conftest import SCENARIO_DIR

from slam.core.factors import (
    bearing_range_residual,
    between_residual,
    diagonal,
    point_variable,
    pose_information,
    pose_variable,
    prior_residual,
)
from slam.core.least_squares import build_system, factorize
from slam.core.rng import Rng
from slam.core.sim import build_episode
from slam.graph_based.variable_ordering import (
    Pair,
    Row,
    back_substitute,
    bayes_net,
    cost,
    eliminate,
    eliminate_variable,
    minimum_degree,
    nested_dissection,
)
from slam.maps.loader import load_scenario


def _grid(n: int) -> tuple[list[Pair], list[tuple[float, float]]]:
    """n lanes of n variables, each linked to the next one and to the neighboring lane."""
    links = [(n * r + c, n * r + c + 1) for r in range(n) for c in range(n - 1)]
    links += [(n * r + c, n * r + c + n) for r in range(n - 1) for c in range(n)]
    return links, [(float(c), float(r)) for r in range(n) for c in range(n)]


def _random_graph(count: int, extra: int, rng: Rng) -> tuple[list[Pair], list[int]]:
    links = {(k, k + 1) for k in range(count - 1)}
    while len(links) < count - 1 + extra:
        i, j = rng.below(count), rng.below(count)
        if i != j:
            links.add((min(i, j), max(i, j)))
    order = list(range(count))
    rng.shuffle(order)
    return sorted(links), order


def _joined_through(links: list[Pair], gone: set[int], a: int, b: int) -> bool:
    """Is there a path from a to b whose inner variables are all in `gone`?"""
    seen, stack = {a}, [a]
    while stack:
        v = stack.pop()
        for i, j in links:
            u = j if i == v else i if j == v else v
            if u == b:
                return True
            if u in gone and u not in seen:
                seen.add(u)
                stack.append(u)
    return False


def test_the_factor_is_nonzero_exactly_where_a_path_through_eliminated_variables_exists() -> None:
    rng = Rng(3)
    for _ in range(10):
        links, order = _random_graph(9, 4, rng)
        columns = {(min(c), max(c)) for c in eliminate(9, links, order).columns}
        place = {v: k for k, v in enumerate(order)}
        for i in range(9):
            for j in range(i + 1, 9):
                gone = {v for v in range(9) if place[v] < min(place[i], place[j])}
                assert ((i, j) in columns) == _joined_through(links, gone, i, j)


def test_a_tree_has_an_order_without_fill_and_a_cycle_has_none() -> None:
    tree = [(0, 1), (0, 2), (0, 3), (3, 4), (3, 5), (5, 6)]
    assert eliminate(7, tree, minimum_degree(7, tree)).fill == []
    assert len(eliminate(7, tree, range(7)).fill) > 0
    rng = Rng(1)
    cycle = [(k, (k + 1) % 9) for k in range(9)]
    for _ in range(20):
        order = list(range(9))
        rng.shuffle(order)
        assert len(eliminate(9, cycle, order).fill) == 6


def test_cost_of_a_dense_factor_and_of_a_chain() -> None:
    n = 7
    clique = [(i, j) for i in range(n) for j in range(i + 1, n)]
    dense = cost(eliminate(n, clique, range(n)), range(n), [1] * n)
    assert (dense.nnz, dense.operations) == (n * (n + 1) // 2, n * (n + 1) * (2 * n + 1) // 6)
    # A chain of poses: every block column but the last holds 6 + 5 + 4 entries.
    chain = [(k, k + 1) for k in range(9)]
    poses = cost(eliminate(10, chain, range(10)), range(10), [3] * 10)
    assert (poses.nnz, poses.operations) == (9 * 15 + 6, 9 * 77 + 14)


@pytest.mark.parametrize("n", [5, 8])
def test_every_order_of_a_grid_leaves_a_clique_of_a_whole_line(n: int) -> None:
    links, positions = _grid(n)
    count = n * n
    rng = Rng(2)
    orders = [list(range(count)), minimum_degree(count, links), nested_dissection(links, positions)]
    for _ in range(5):
        order = list(range(count))
        rng.shuffle(order)
        orders.append(order)
    for order in orders:
        assert sorted(order) == list(range(count))
        spent = cost(eliminate(count, links, order), order, [1] * count).operations
        assert spent >= sum(k * k for k in range(1, n + 1))


def test_good_orders_of_a_grid_grow_with_the_third_power() -> None:
    def spent(n: int) -> tuple[int, int]:
        links, positions = _grid(n)
        orders = [list(range(n * n)), nested_dissection(links, positions)]
        row, dissection = [
            cost(eliminate(n * n, links, o), o, [1] * n * n).operations for o in orders
        ]
        return row, dissection

    (row7, cut7), (row15, cut15) = spent(7), spent(15)
    assert row15 / row7 > (15 / 7) ** 3.8
    assert cut15 / cut7 < (15 / 7) ** 3.6
    assert (row15, cut15) == (52907, 29978)


def test_nested_dissection_puts_the_separator_last() -> None:
    links, positions = _grid(7)
    order = nested_dissection(links, positions)
    assert sorted(order[-7:]) == [7 * r + 3 for r in range(7)]
    left, right = set(order[:21]), set(order[21:42])
    assert not any((i in left and j in right) or (i in right and j in left) for i, j in links)
    # Without distinct positions there is nothing to split.
    assert nested_dissection([(0, 1), (1, 2), (2, 3)], [(1.0, 1.0)] * 4) == [0, 1, 2, 3]


# Four poses on a line, driven around a loop: prior, three odometry steps, the way back.
ROWS = [
    Row({0: 2.0}, 0.0),
    Row({0: -1.0, 1: 1.0}, 1.0),
    Row({1: -1.0, 2: 1.0}, 1.1),
    Row({2: -1.0, 3: 1.0}, -0.9),
    Row({0: -1.0, 3: 1.0}, 0.9),
]


@pytest.mark.parametrize("order", [[0, 1, 2, 3], [1, 2, 0, 3], [3, 1, 0, 2]])
def test_the_bayes_net_is_the_cholesky_factor_and_solves_the_problem(order: list[int]) -> None:
    a = np.array([[row.coefficients.get(v, 0.0) for v in order] for row in ROWS])
    b = np.array([row.rhs for row in ROWS])
    net = bayes_net(ROWS, order)
    r = np.zeros((4, 4))
    for k, c in enumerate(net):
        r[k, k] = c.r
        for u, s in c.parents.items():
            r[k, order.index(u)] = s
    assert r == pytest.approx(np.linalg.cholesky(a.T @ a).T, abs=1e-12)
    found = back_substitute(net)
    assert [found[v] for v in order] == pytest.approx(np.linalg.lstsq(a, b, rcond=None)[0])


def test_the_graph_predicts_the_parents_of_every_conditional() -> None:
    links = [(0, 1), (1, 2), (2, 3), (0, 3)]
    for order in ([0, 1, 2, 3], [1, 3, 0, 2]):
        columns = eliminate(4, links, order).columns
        for c in bayes_net(ROWS, order):
            assert sorted(c.parents) == sorted(u for u, v in columns if v == c.variable)


def test_a_variable_without_a_factor_cannot_be_eliminated() -> None:
    with pytest.raises(ValueError, match="no factor"):
        eliminate_variable(ROWS, 7)


def test_predicted_structure_matches_the_factorization_of_loop01_ring() -> None:
    sc = load_scenario(SCENARIO_DIR / "loop01_ring.yaml")
    steps = build_episode(
        sc.grid, list(sc.waypoints), sc.step_meters, sc.sensor, sc.landmarks, sc.sigma_xy,
        sc.sigma_theta, sc.seed,
    ).steps
    assert sc.landmarks is not None
    n = len(steps)
    information, sensor = pose_information(0.05, 0.035), diagonal(400.0, 1111.0)
    variables = [pose_variable(s.gt) for s in steps]
    variables += [point_variable(p[0], p[1]) for p in sc.landmarks]
    residuals = [prior_residual(0, steps[0].gt, information)]
    links: list[Pair] = []
    for step in steps:
        if step.odom is not None:
            residuals.append(between_residual(step.t - 1, step.t, step.odom, information))
            links.append((step.t - 1, step.t))
        for z in step.obs or ():
            residuals.append(
                bearing_range_residual(step.t, n + z.id, z.range, z.bearing, sensor)
            )
            links.append((step.t, n + z.id))
    system = build_system(variables, residuals, [v.value for v in variables])
    dims = [v.dim for v in variables]
    natural = list(range(len(dims)))
    seen = {}
    for name, order in [
        ("landmarks last", natural),
        ("landmarks first", natural[n:] + natural[:n]),
        ("minimum degree", minimum_degree(len(dims), links)),
    ]:
        elimination = eliminate(len(dims), links, order)
        factor = factorize(system, order)
        assert factor is not None
        assert sorted(factor.fill) == sorted(elimination.fill)
        spent = cost(elimination, order, dims)
        assert spent.nnz == factor.nnz
        seen[name] = (spent.nnz, spent.operations)
    assert seen["landmarks last"] == (2082, 24484)
    assert seen["landmarks first"] == (14349, 1369665)
    assert seen["minimum degree"] == (1968, 21718)
