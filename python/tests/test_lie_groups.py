"""foundations.lie_groups: closed forms, the worked examples of the page, and the claims
about first-order propagation checked by sampling."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.linalg import svd
from slam.core.rng import Rng
from slam.core.types import Pose3, Vec3
from slam.foundations.lie_groups import (
    UncertainPose,
    angle_between,
    compound,
    error,
    euler_interpolation,
    geodesic,
    inverted,
    perturb,
    planar,
    repeat,
    squared_distance,
    world_covariance,
)

ORIGIN = Pose3(se3.IDENTITY, (0.0, 0.0, 0.0))


def _diagonal(*sigma: float) -> list[list[float]]:
    return [[s * s if i == j else 0.0 for j in range(len(sigma))] for i, s in enumerate(sigma)]


def test_geodesic_turns_at_a_constant_rate_and_is_shortest() -> None:
    start, end = (0.2, -0.3, 0.1), (1.4, 1.2, 2.0)
    a, b = se3.from_rpy(*start), se3.from_rpy(*end)
    total = angle_between(a, b)
    n = 40
    path = [geodesic(a, b, k / n) for k in range(n + 1)]
    for p, q in zip(path[:-1], path[1:], strict=True):
        assert angle_between(p, q) == pytest.approx(total / n, abs=1e-12)
    euler = [euler_interpolation(start, end, k / n) for k in range(n + 1)]
    length = sum(angle_between(p, q) for p, q in zip(euler[:-1], euler[1:], strict=True))
    assert length > 1.05 * total
    assert euler[0] == a and euler[-1] == b
    assert path[-1] == pytest.approx(b, abs=1e-14)


def test_euler_and_geodesic_agree_about_one_axis() -> None:
    for s in (0.0, 0.3, 1.0):
        turned = geodesic(se3.IDENTITY, se3.from_rpy(0.0, 0.0, 1.2), s)
        assert turned == pytest.approx(euler_interpolation((0, 0, 0), (0, 0, 1.2), s), abs=1e-15)


def test_two_step_example_of_the_page() -> None:
    step = UncertainPose(Pose3(se3.IDENTITY, (1.0, 0.0, 0.0)), _diagonal(0, 0, 0, 0, 0, 0.1))
    out = repeat(ORIGIN, step, 2)
    assert planar(out[1].covariance) == [[0, 0, 0], [0, 0, 0], [0, 0, 0.1 * 0.1]]
    expected = [[0.0, 0.0, 0.0], [0.0, 0.01, 0.01], [0.0, 0.01, 0.02]]
    assert np.array(planar(out[2].covariance)) == pytest.approx(np.array(expected), abs=1e-17)
    assert out[2].mean.t == (2.0, 0.0, 0.0)


def test_error_inverts_perturb() -> None:
    mean = se3.from_degrees((1.0, 2.0, 0.5, 10.0, 20.0, 30.0))
    xi = [0.1, -0.2, 0.3, 0.4, -0.5, 0.6]
    assert error(mean, perturb(mean, xi)) == pytest.approx(xi, abs=1e-14)


def test_covariances_against_samples() -> None:
    """Compound, inverse and the change of side, each against the sample covariance."""
    rng = Rng(7)
    a = UncertainPose(se3.from_degrees((1, 2, 0, 10, -20, 60)), _diagonal(*[0.02] * 3, *[0.03] * 3))
    b = UncertainPose(se3.from_degrees((2, 0, 1, 0, 30, -40)), _diagonal(*[0.03] * 3, *[0.02] * 3))
    ab, ia, world = compound(a, b), inverted(a), world_covariance(a)
    n = 6000
    seen: list[list[list[float]]] = [[], [], []]
    for _ in range(n):
        ta = perturb(a.mean, [math.sqrt(a.covariance[i][i]) * rng.gaussian() for i in range(6)])
        tb = perturb(b.mean, [math.sqrt(b.covariance[i][i]) * rng.gaussian() for i in range(6)])
        seen[0].append(error(ab.mean, se3.compose(ta, tb)))
        seen[1].append(error(ia.mean, se3.inverse(ta)))
        rho, phi = se3.se3_log(se3.compose(ta, se3.inverse(a.mean)))
        seen[2].append([*rho, *phi])
    for predicted, samples in zip((ab.covariance, ia.covariance, world), seen, strict=True):
        s = np.array(samples)
        measured = s.T @ s / n
        size = np.sqrt(np.diag(np.array(predicted)))
        # Entries as correlations: the sampling error is about 1/sqrt(n) = 0.013.
        assert (measured - np.array(predicted)) / np.outer(size, size) == pytest.approx(
            np.zeros((6, 6)), abs=0.06
        )
    assert planar(ab.covariance) == [list(row) for row in zip(*planar(ab.covariance), strict=True)]


def _coverage(count: int, sigma: Vec3, samples: int) -> tuple[float, float]:
    """Share of sampled end poses inside the 95 % region of the group Gaussian and of the
    Gaussian over (x, y, theta) with the same first-order moments."""
    step = UncertainPose(
        Pose3(se3.IDENTITY, (1.0, 0.0, 0.0)), _diagonal(sigma[0], sigma[1], 0, 0, 0, sigma[2])
    )
    final = repeat(ORIGIN, step, count)[-1]
    on_group = planar(final.covariance)
    # The heading of the mean is 0, so both Gaussians have the same covariance matrix.
    rng = Rng(11)
    limit = 7.814727903251179  # chi-square quantile, 3 degrees of freedom, 0.95
    inside = [0, 0]
    for _ in range(samples):
        pose = ORIGIN
        for _ in range(count):
            along, across, turn = (s * rng.gaussian() for s in sigma)
            xi = [along, across, 0.0, 0.0, 0.0, turn]
            pose = se3.compose(pose, perturb(step.mean, xi))
        e = error(final.mean, pose)
        flat = [pose.t[0] - final.mean.t[0], pose.t[1], math.atan2(pose.r[3], pose.r[0])]
        inside[0] += squared_distance([e[0], e[1], e[5]], on_group) <= limit
        inside[1] += squared_distance(flat, on_group) <= limit
    return inside[0] / samples, inside[1] / samples


def test_the_group_covariance_covers_the_banana() -> None:
    group, flat = _coverage(10, (0.1, 0.05, 0.15), 1500)
    assert group > 0.86
    assert flat < 0.79


def test_first_order_propagation_fails_when_the_heading_error_dominates() -> None:
    """20 steps of 0.1 rad leave a heading deviation of 0.45 rad. The spread along the path is
    then a second-order effect that the propagation does not see."""
    group, _ = _coverage(20, (0.02, 0.02, 0.1), 800)
    assert group < 0.6


def test_squared_distance_of_singular_covariance() -> None:
    assert squared_distance([1.0, 0.0], [[0.0, 0.0], [0.0, 1.0]]) == math.inf
    assert squared_distance([3.0, 2.0], [[9.0, 0.0], [0.0, 1.0]]) == pytest.approx(5.0)
    # Principal axes of a covariance come from the same SVD that solves linear systems.
    assert svd([[2.0, 1.0], [1.0, 2.0]]).s == pytest.approx([3.0, 1.0])
