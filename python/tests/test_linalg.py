"""core.linalg: the decomposition against numpy, its invariants, and the doubles that the
C++ test_linalg pins too."""

import math

import numpy as np
import pytest

from slam.core import se3
from slam.core.linalg import (
    congruence,
    determinant,
    flat3,
    matmul,
    nearest_rotation,
    null_vector,
    rows3,
    singular_values,
    svd,
    transposed,
)
from slam.core.rng import Rng


def _random(rng: Rng, m: int, n: int) -> list[list[float]]:
    return [[rng.gaussian() for _ in range(n)] for _ in range(m)]


def _check(a: list[list[float]]) -> None:
    f = svd(a)
    m, n = len(a), len(a[0])
    k = min(m, n)
    u, v = np.array(f.u), np.array(f.v)
    assert u.shape == (m, k) and v.shape == (n, n) and len(f.s) == n
    assert f.s == sorted(f.s, reverse=True)
    assert u.T @ u == pytest.approx(np.eye(k), abs=1e-14)
    assert v.T @ v == pytest.approx(np.eye(n), abs=1e-14)
    assert u @ np.diag(f.s[:k]) @ v[:, :k].T == pytest.approx(np.array(a), abs=1e-13)
    assert f.s[:k] == pytest.approx(np.linalg.svd(np.array(a), compute_uv=False), abs=1e-13)
    assert singular_values(a)[:k] == pytest.approx(f.s[:k], abs=1e-13)


@pytest.mark.parametrize("shape", [(1, 1), (3, 3), (6, 4), (4, 6), (8, 9), (9, 9), (30, 9)])
def test_svd_matches_numpy(shape: tuple[int, int]) -> None:
    rng = Rng(3)
    for _ in range(5):
        _check(_random(rng, *shape))


def test_svd_of_rank_deficient_matrices() -> None:
    _check([[0.0, 0.0, 0.0]] * 3)
    _check([[1.0, 2.0, 3.0], [2.0, 4.0, 6.0], [-1.0, -2.0, -3.0]])
    _check([[0.0, 0.0, 0.0], [0.0, 5.0, 0.0], [0.0, 0.0, 0.0]])
    # An essential matrix has two equal singular values and one that is zero.
    t, r = (0.3, -0.5, 0.8), se3.so3_exp((0.4, -0.1, 0.7))
    e = rows3(se3.multiply(se3.skew(t), r))
    _check(e)
    s = svd(e).s
    assert s[0] == pytest.approx(s[1], abs=1e-15) and s[2] < 1e-15
    assert s[0] == pytest.approx(math.sqrt(0.98))


def test_small_singular_values_keep_their_relative_accuracy() -> None:
    s = svd([[1.0, 0.0], [0.0, 1e-9]]).s
    assert s == [1.0, 1e-9]


def test_null_vector_solves_the_homogeneous_system() -> None:
    rng = Rng(5)
    x = [0.5, -0.5, 0.1, 0.7]
    # Rows made orthogonal to x; x is then the only solution up to its length.
    xx = sum(v * v for v in x)
    for count in (3, 4, 25):
        rows = []
        for row in _random(rng, count, 4):
            along = sum(a * b for a, b in zip(row, x, strict=True)) / xx
            rows.append([a - along * b for a, b in zip(row, x, strict=True)])
        found = null_vector(rows)
        sign = math.copysign(1.0, found[0])
        assert [sign * v * math.sqrt(xx) for v in found] == pytest.approx(x, abs=1e-13)


def test_nearest_rotation() -> None:
    r = se3.so3_exp((0.3, -1.2, 0.4))
    # Scaling does not move the nearest rotation, and a rotation is its own.
    assert nearest_rotation(tuple(3.0 * v for v in r)) == pytest.approx(r, abs=1e-14)  # type: ignore[arg-type]
    rng = Rng(9)
    m = flat3(_random(rng, 3, 3))
    best = nearest_rotation(m)
    assert determinant(best) == pytest.approx(1.0, abs=1e-14)
    assert se3.multiply(best, se3.transpose(best)) == pytest.approx(se3.IDENTITY, abs=1e-14)

    def distance(q: tuple[float, ...]) -> float:
        return sum((a - b) ** 2 for a, b in zip(q, m, strict=True))

    for _ in range(50):
        turn = (rng.gaussian(0, 0.3), rng.gaussian(0, 0.3), rng.gaussian(0, 0.3))
        assert distance(se3.multiply(best, se3.so3_exp(turn))) >= distance(best)


def test_products() -> None:
    rng = Rng(2)
    a, b = _random(rng, 3, 4), _random(rng, 4, 2)
    assert np.array(matmul(a, b)) == pytest.approx(np.array(a) @ np.array(b), abs=1e-15)
    half = _random(rng, 4, 4)
    p = congruence(half, [[float(i == j) for j in range(4)] for i in range(4)])
    out = congruence(a, p)
    assert out == transposed(out)
    assert np.array(out) == pytest.approx(np.array(a) @ np.array(p) @ np.array(a).T, abs=1e-13)
    m = flat3(_random(rng, 3, 3))
    assert determinant(m) == pytest.approx(np.linalg.det(np.array(rows3(m))), abs=1e-14)


def test_pinned_doubles_shared_with_cpp() -> None:
    f = svd([[1.0, 2.0, 0.5], [-0.3, 0.7, 1.1], [2.0, -1.0, 0.4], [0.2, 0.9, -1.3]])
    assert [x.hex() for x in f.s] == PIN_S
    assert [x.hex() for x in f.u[0]] == PIN_U
    assert [x.hex() for x in f.v[2]] == PIN_V
    x = null_vector([[1.0, 2.0, 3.0, 4.0], [0.5, -1.0, 2.0, 0.25], [3.0, 1.0, -1.0, 2.0]])
    assert [v.hex() for v in x] == PIN_NULL


PIN_S = [
    "0x1.419fd39c71edap+1",
    "0x1.28b1d39bde012p+1",
    "0x1.bf594e462b0bep+0",
]
PIN_U = [
    "0x1.a117941505762p-1",
    "0x1.c6b6ca2fa9fe4p-2",
    "0x1.e8361db26b785p-7",
]
PIN_V = [
    "0x1.207239d06a593p-4",
    "0x1.49917963efe1ep-2",
    "0x1.e36a44df7b679p-1",
]
PIN_NULL = [
    "0x1.43d1362484912p-2",
    "0x1.43d1362484912p-1",
    "0x1.43d1362484912p-2",
    "-0x1.43d1362484910p-1",
]
