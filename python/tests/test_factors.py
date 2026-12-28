"""core/factors: errors, Jacobians and the gauge freedom of the planar SLAM graph."""

from __future__ import annotations

import math
from collections.abc import Callable

import pytest

from slam.core.factors import (
    bearing_range_error,
    bearing_range_jacobians,
    bearing_range_residual,
    between_error,
    between_jacobians,
    between_residual,
    diagonal,
    point_variable,
    pose_information,
    pose_variable,
    prior_residual,
    retract_pose,
    to_pose,
)
from slam.core.geometry import pose_compose, pose_minus
from slam.core.least_squares import Matrix, Residual, Variable, Vector, build_system, factorize
from slam.core.rng import Rng
from slam.core.types import Pose, Twist


def _random_pose(rng: Rng) -> Vector:
    return [rng.gaussian(0.0, 2.0), rng.gaussian(0.0, 2.0), rng.gaussian(0.0, 1.0)]


def _numerical(
    error: Callable[[Vector], Vector], x: Vector, retract: Callable[[Vector, Vector], Vector]
) -> Matrix:
    h = 1e-6
    columns = []
    for c in range(len(x)):
        up = error(retract(x, [h if k == c else 0.0 for k in range(len(x))]))
        down = error(retract(x, [-h if k == c else 0.0 for k in range(len(x))]))
        columns.append([(u - d) / (2.0 * h) for u, d in zip(up, down, strict=True)])
    return [list(row) for row in zip(*columns, strict=True)]


def _assert_close(a: Matrix, b: Matrix, tol: float) -> None:
    for row_a, row_b in zip(a, b, strict=True):
        assert row_a == pytest.approx(row_b, abs=tol)


def _add(v: Vector, d: Vector) -> Vector:
    return [a + b for a, b in zip(v, d, strict=True)]


def test_between_jacobians_match_central_differences() -> None:
    rng = Rng(3)
    for _ in range(20):
        xi, xj = _random_pose(rng), _random_pose(rng)
        h = pose_minus(to_pose(xi), to_pose(xj))
        z = Twist(h.dx + 0.3, h.dy - 0.2, h.dtheta + 0.1)
        ji, jj = between_jacobians(xi, xj)
        by_i = _numerical(lambda v, b=xj, m=z: between_error(v, b, m), xi, retract_pose)
        by_j = _numerical(lambda v, a=xi, m=z: between_error(a, v, m), xj, retract_pose)
        _assert_close(ji, by_i, 1e-8)
        _assert_close(jj, by_j, 1e-8)


def test_bearing_range_jacobians_match_central_differences() -> None:
    rng = Rng(4)
    for _ in range(20):
        x = _random_pose(rng)
        landmark = [x[0] + 1.0 + rng.uniform01(), x[1] - 2.0 * rng.uniform01()]
        r, b = (-e for e in bearing_range_error(x, landmark, 0.0, 0.0))
        jx, jl = bearing_range_jacobians(x, landmark)

        def error(pose: Vector, point: Vector, r: float = r, b: float = b) -> Vector:
            return bearing_range_error(pose, point, r, b)

        by_pose = _numerical(lambda v, m=landmark, e=error: e(v, m), x, retract_pose)
        by_landmark = _numerical(lambda v, p=x, e=error: e(p, v), landmark, _add)
        _assert_close(jx, by_pose, 1e-7)
        _assert_close(jl, by_landmark, 1e-7)


def test_bearing_range_has_no_jacobian_at_range_zero() -> None:
    with pytest.raises(ZeroDivisionError):
        bearing_range_jacobians([1.0, 2.0, 0.3], [1.0, 2.0])


def test_errors_vanish_at_exact_measurements_and_wrap() -> None:
    a = Pose(1.0, -2.0, 3.0)
    u = Twist(0.5, 0.25, 0.4)
    b = pose_compose(a, u)  # the heading passes pi here
    e = between_error([a.x, a.y, a.theta], [b.x, b.y, b.theta], u)
    assert e == pytest.approx([0.0, 0.0, 0.0], abs=1e-15)
    # Predicted -3.1 against measured 3.1 is an error of 0.083, not 6.2.
    e = between_error([0.0, 0.0, 0.0], [0.0, 0.0, -3.1], Twist(0.0, 0.0, 3.1))
    assert e[2] == pytest.approx(6.2 - 2.0 * math.pi)
    e = bearing_range_error([0.0, 0.0, 0.0], [-1.0, -0.01], 1.0, 3.1)
    assert abs(e[1]) < 0.06


def test_information_is_inverse_variance() -> None:
    _assert_close(pose_information(0.5, 0.1), diagonal(4.0, 4.0, 100.0), 1e-9)


def _graph() -> tuple[list[Variable], list[Residual], list[Vector]]:
    """Three poses, one landmark, deliberately inconsistent measurements."""
    poses = [Pose(0.0, 0.0, 0.2), Pose(1.1, 0.3, 0.9), Pose(1.5, 1.6, -2.0)]
    variables = [pose_variable(p) for p in poses] + [point_variable(2.0, -1.0)]
    omega = pose_information(0.1, 0.05)
    residuals = [
        between_residual(0, 1, Twist(1.0, 0.1, 0.5), omega),
        between_residual(1, 2, Twist(0.9, 0.7, -2.5), omega),
        between_residual(0, 2, Twist(1.8, 1.0, -2.0), omega),
        bearing_range_residual(0, 3, 2.1, -0.7, diagonal(400.0, 1000.0)),
        bearing_range_residual(2, 3, 2.9, 0.6, diagonal(400.0, 1000.0)),
    ]
    return variables, residuals, [v.value for v in variables]


def test_gauge_freedom_is_the_null_space_of_h_at_any_state() -> None:
    """Moving the world frame changes no relative measurement, so H n = 0 for the two
    translations and the rotation about the origin, also away from the minimum."""
    variables, residuals, state = _graph()
    system = build_system(variables, residuals, state)
    h, b = system.dense([0, 1, 2, 3])
    n_x: Vector = []
    n_y: Vector = []
    n_r: Vector = []
    for value in state:
        pose = len(value) == 3
        n_x += [1.0, 0.0, 0.0][: len(value)]
        n_y += [0.0, 1.0, 0.0][: len(value)]
        n_r += [-value[1], value[0], 1.0] if pose else [-value[1], value[0]]
    scale = max(abs(v) for row in h for v in row)
    for n in (n_x, n_y, n_r):
        products = [sum(a * x for a, x in zip(row, n, strict=True)) for row in h]
        assert max(abs(v) for v in products) < 1e-12 * scale
        assert abs(sum(a * x for a, x in zip(b, n, strict=True))) < 1e-10 * scale
    assert factorize(system) is None  # singular without a gauge


def test_one_prior_removes_the_gauge_freedom() -> None:
    variables, residuals, state = _graph()
    residuals.append(prior_residual(0, Pose(0.0, 0.0, 0.2), pose_information(0.01, 0.01)))
    system = build_system(variables, residuals, state)
    factor = factorize(system)
    assert factor is not None
    # The covariance of the anchored pose is that of its prior: the relative
    # measurements say nothing about where the first pose is.
    cov = factor.covariance(0, 0)
    assert [cov[k][k] for k in range(3)] == pytest.approx([1e-4, 1e-4, 1e-4], rel=1e-6)


def test_prior_error_and_retraction_wrap() -> None:
    prior = prior_residual(0, Pose(1.0, 2.0, 3.1), diagonal(1.0, 1.0, 1.0))
    e, jacobians = prior.evaluate([[0.5, 2.5, -3.1]])
    assert e == pytest.approx([0.5, -0.5, 6.2 - 2.0 * math.pi])
    numerical = _numerical(lambda v: prior.evaluate([v])[0], [0.5, 2.5, -3.1], retract_pose)
    _assert_close(jacobians[0], numerical, 1e-8)
    moved = retract_pose([0.0, 0.0, 3.0], [1.0, 2.0, 1.0])
    assert moved == pytest.approx([1.0, 2.0, 4.0 - 2.0 * math.pi])
