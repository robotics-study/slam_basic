"""core.similarity as variables of a graph: the group laws, the derivatives, and a loop of
transforms whose scale has drifted."""

import math

import pytest

from slam.core.factors import diagonal
from slam.core.least_squares import Options, optimize
from slam.core.se3 import so3_exp
from slam.core.similarity import (
    DOF,
    Similarity3,
    act,
    align_points,
    compose,
    from_pose,
    inverse,
    relative_similarity_residual,
    rigid,
    similarity_variable,
    to_similarity,
)

A = Similarity3(1.3, so3_exp((0.3, -0.5, 0.2)), (1.0, 2.0, -1.0))
B = Similarity3(0.8, so3_exp((-0.6, 0.1, 0.9)), (-0.4, 0.7, 2.0))
MEASURED = Similarity3(0.7, so3_exp((0.2, 0.4, 0.5)), (0.3, -0.2, 0.6))


def test_composition_and_inverse_act_like_functions() -> None:
    x = (0.3, -1.2, 2.5)
    assert act(compose(A, B), x) == pytest.approx(act(A, act(B, x)))
    assert act(inverse(A), act(A, x)) == pytest.approx(x)
    assert from_pose(rigid(A)) == Similarity3(1.0, A.r, A.t)


@pytest.mark.parametrize("with_scale", [True, False])
def test_the_derivatives_match_finite_differences(with_scale: bool) -> None:
    dof = DOF if with_scale else DOF - 1
    variables = [similarity_variable(a, with_scale=with_scale) for a in (A, B)]
    values = [v.value for v in variables]
    residual = relative_similarity_residual(0, 1, MEASURED, diagonal(*[1.0] * dof), with_scale)
    error, jacobians = residual.evaluate(values)
    assert len(error) == dof
    h = 1e-6
    for k, v in enumerate(variables):
        for c in range(dof):
            sides = []
            for sign in (h, -h):
                delta = [0.0] * dof
                delta[c] = sign
                moved = list(values)
                moved[k] = v.retract(values[k], delta)
                sides.append(residual.evaluate(moved)[0])
            for r in range(dof):
                expected = (sides[0][r] - sides[1][r]) / (2.0 * h)
                assert jacobians[k][r][c] == pytest.approx(expected, abs=1e-8)


def test_the_error_vanishes_when_the_nodes_agree() -> None:
    residual = relative_similarity_residual(0, 1, compose(inverse(A), B), diagonal(*[1.0] * DOF))
    values = [similarity_variable(a).value for a in (A, B)]
    assert residual.evaluate(values)[0] == pytest.approx([0.0] * DOF, abs=1e-12)


def test_a_loop_divides_the_drift_of_the_scale() -> None:
    """Every odometry edge shrinks the map by 3 percent. The loop back to the start says that
    the scale is 1, and the optimum gives every edge the same share."""
    n, shrink = 8, 0.97
    step = Similarity3(shrink, so3_exp((0.0, 0.0, 2.0 * math.pi / n)), (1.0, 0.0, 0.0))
    nodes = [Similarity3(1.0, so3_exp((0.0, 0.0, 0.0)), (0.0, 0.0, 0.0))]
    for _ in range(n - 1):
        nodes.append(compose(nodes[-1], step))
    loop = Similarity3(1.0, step.r, step.t)
    weight = diagonal(*[1.0] * DOF)
    edges = [relative_similarity_residual(i, i + 1, step, weight) for i in range(n - 1)]
    edges.append(relative_similarity_residual(n - 1, 0, loop, weight))
    variables = [similarity_variable(a, fixed=i == 0) for i, a in enumerate(nodes)]
    result = optimize(variables, edges, Options(step_tolerance=1e-10))
    found = [to_similarity(v).s for v in result.state]
    assert result.status == "converged"
    ratios = [b / a for a, b in zip(found, found[1:], strict=False)] + [1.0 / found[-1]]
    assert math.prod(ratios) == pytest.approx(1.0)
    # Without the loop the last node would have scale 0.97 ** 7 = 0.81.
    assert min(found) > 0.95


def test_alignment_recovers_a_similarity() -> None:
    source = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 2.0, 0.0), (0.0, 0.0, 3.0)]
    found = align_points(source, [act(A, x) for x in source], with_scale=True)
    assert found.s == pytest.approx(A.s)
    assert found.r == pytest.approx(A.r) and found.t == pytest.approx(A.t)
