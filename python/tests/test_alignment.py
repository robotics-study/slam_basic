"""core.alignment: eigenvectors, normal equations and truncated steps against numpy."""

import math

import numpy as np

from slam.core.alignment import (
    Floats,
    moved,
    normal_equations,
    outer,
    shapes,
    solve_determined,
    squared_errors,
    step_pose,
    symmetric_eigen,
    symmetric_inverse,
    turned,
)
from slam.core.se3 import compose, se3_exp

RNG = np.random.default_rng(11)


def _full(m: Floats) -> Floats:
    out: Floats = m[:, [0, 1, 2, 1, 3, 4, 2, 4, 5]].reshape(-1, 3, 3)
    return out


def _positive(n: int) -> Floats:
    a = RNG.normal(size=(n, 3, 3))
    m = a @ a.transpose(0, 2, 1) + 0.1 * np.eye(3)
    out: Floats = m.reshape(n, 9)[:, [0, 1, 2, 4, 5, 8]]
    return out


def test_eigenvalues_and_eigenvectors() -> None:
    special = np.array([
        [1.0, 0.0, 0.0, 1.0, 0.0, 1.0],  # every direction is an eigenvector
        [1.0, 0.0, 0.0, 3.0, 0.0, 2.0],  # diagonal, not in descending order
        [0.0] * 6,
        [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],  # rank one
    ])
    m = np.concatenate([_positive(200), special])
    values, axes = symmetric_eigen(m)
    assert np.allclose(values, np.linalg.eigvalsh(_full(m))[:, ::-1], rtol=0, atol=1e-13)
    assert np.allclose(axes @ axes.transpose(0, 2, 1), np.eye(3), atol=1e-14)
    rebuilt = axes.transpose(0, 2, 1) @ (values[:, :, None] * axes)
    assert np.allclose(rebuilt, _full(m), atol=1e-13)


def test_shapes_of_a_plane_and_of_a_line() -> None:
    """The last axis of points on a plane is its normal, the first axis of points on a line
    is its direction."""
    n, u = np.array([1.0, 2.0, 2.0]) / 3.0, np.array([2.0, 1.0, -2.0]) / 3.0
    v = np.cross(n, u)
    a = RNG.uniform(-1.0, 1.0, (20, 2))
    points = np.concatenate([np.outer(a[:, 0], u) + np.outer(a[:, 1], v), np.outer(a[:, 0], u)])
    got = shapes(points, np.array([range(20), range(20, 40)]))
    assert abs(abs(got.axes[0, 2] @ n) - 1.0) < 1e-13 and abs(got.values[0, 2]) < 1e-15
    assert abs(abs(got.axes[1, 0] @ u) - 1.0) < 1e-13 and abs(got.values[1, 1]) < 1e-15
    assert np.allclose(got.mean[0], points[:20].mean(axis=0))


def test_inverse_outer_product_and_quadratic_form() -> None:
    m, e = _positive(50), RNG.normal(size=(50, 3))
    assert np.allclose(_full(symmetric_inverse(m)) @ _full(m), np.eye(3), atol=1e-10)
    assert np.allclose(_full(outer(e)), e[:, :, None] * e[:, None, :])
    assert np.allclose(squared_errors(e, m), np.einsum("ni,nij,nj->n", e, _full(m), e))


def test_normal_equations_are_the_sum_over_the_pairs() -> None:
    y, e, m, w = RNG.normal(size=(30, 3)), RNG.normal(size=(30, 3)), _positive(30), RNG.random(30)
    h, b = normal_equations(y, e, m, w)
    want_h, want_b = np.zeros((6, 6)), np.zeros(6)
    for k in range(30):
        x, yy, z = y[k]
        j = np.hstack([np.eye(3), -np.array([[0.0, -z, yy], [z, 0.0, -x], [-yy, x, 0.0]])])
        want_h += w[k] * j.T @ _full(m)[k] @ j
        want_b += w[k] * j.T @ _full(m)[k] @ e[k]
    assert np.allclose(h, want_h, atol=1e-12) and np.allclose(b, want_b, atol=1e-12)
    assert normal_equations(y[:0], e[:0], m[:0], w[:0]) == ([[0.0] * 6] * 6, [0.0] * 6)


def test_the_gradient_is_that_of_the_cost() -> None:
    """b is half the derivative of sum w e^T M e along T <- Exp(xi) T."""
    pose = se3_exp((0.3, -0.2, 0.1), (0.2, 0.1, -0.4))
    a, q, m, w = RNG.normal(size=(9, 3)), RNG.normal(size=(9, 3)), _positive(9), RNG.random(9)

    def cost(k: int, step: float) -> float:
        x = [0.0] * 6
        x[k] = step
        return float(w @ squared_errors(moved(compose(step_pose(x), pose), a) - q, m))

    _, b = normal_equations(moved(pose, a), moved(pose, a) - q, m, w)
    for k in range(6):
        assert math.isclose(b[k], (cost(k, 1e-5) - cost(k, -1e-5)) / 4e-5, abs_tol=1e-8)
    assert np.allclose(turned(pose, a) + pose.t, moved(pose, a))


def test_directions_below_the_threshold_do_not_move() -> None:
    q, _ = np.linalg.qr(RNG.normal(size=(6, 6)))
    s = np.array([9.0, 7.0, 5.0, 3.0, 1.0, 0.01])
    h, b = (q * s) @ q.T, RNG.normal(size=6)
    full, rank = solve_determined(h.tolist(), b.tolist())
    assert rank == 6 and np.allclose(full, -np.linalg.solve(h, b), rtol=1e-10)
    cut, rank = solve_determined(h.tolist(), b.tolist(), 0.5)
    assert rank == 5 and abs(q[:, 5] @ cut) < 1e-12
    assert np.allclose(q[:, :5].T @ cut, q[:, :5].T @ full, atol=1e-10)
    # Without a threshold only rounding noise is cut off.
    s[5] = 0.0
    assert solve_determined(((q * s) @ q.T).tolist(), b.tolist())[1] == 5
