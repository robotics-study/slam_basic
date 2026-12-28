"""The splitmix64 contract: golden values pin the bit-identical cross-language stream.

These constants ARE the contract — C++ must reproduce them exactly (the C++ test
suite asserts the same numbers). If a golden changes, every language mirror breaks
on purpose."""

import math

import pytest

from slam.core.rng import Rng, Stream, substream


def test_libm_scalar_golden() -> None:
    """math.sin/math.cos ARE the scalar libSystem implementations — that is what C++
    must reach too (it routes sin/cos through dlsym-resolved pointers; Apple clang
    otherwise folds same-argument (sin, cos) pairs into __sincos_stret, whose SIMD
    result differs from the scalar one by 1 ulp on rare inputs). This input is a
    KNOWN divergence point: the pinned sin value here is what the SIMD fold does NOT
    return — C++ reading the folded variant fails these goldens (the C++ test_rng
    pins the same values through libm_sin/libm_cos).
    """
    x = float.fromhex("0x1.f9cbc4269ab30p-2")
    assert math.sin(x) == float.fromhex("0x1.e57a6c8be62efp-2")
    assert math.cos(x) == float.fromhex("0x1.c2cd1ba67a4fdp-1")


def test_splitmix64_golden_u64() -> None:
    r = Rng(0)
    # The reference splitmix64 stream from seed 0 (Steele et al. variant).
    assert r.next_u64() == 0xE220A8397B1DCDAF
    assert r.next_u64() == 0x6E789E6AA1B965F4


def test_splitmix64_golden_seed_42() -> None:
    r = Rng(42)
    assert r.next_u64() == 0xBDD732262FEB6E95
    assert r.next_u64() == 0x28EFE333B266F103


def test_uniform01_golden_and_range() -> None:
    r = Rng(42)
    assert r.uniform01() == 0.7415648787718233
    assert r.uniform01() == 0.1599103928769201
    # Range: exactly 53 bits, [0, 1).
    r2 = Rng(7)
    for _ in range(1000):
        u = r2.uniform01()
        assert 0.0 <= u < 1.0


def test_gaussian_golden() -> None:
    # cos-branch Box-Muller, two draws per gaussian — golden pairs pin the order.
    assert Rng(42).gaussian() == 0.8822489062222688
    assert Rng(0).gaussian() == -1.8839083333524402


def test_gaussian_affine_and_determinism() -> None:
    # gaussian(mu, sigma) = mu + sigma * standard(golden pair) — same draws, affine.
    r = Rng(42)
    assert r.gaussian(1.0, 2.0) == pytest.approx(1.0 + 2.0 * 0.8822489062222688, rel=1e-12)
    # Same seed -> identical stream.
    a = [Rng(5).gaussian() for _ in range(3)]
    b = [Rng(5).gaussian() for _ in range(3)]
    assert a == b


def test_gaussian_statistics_sanity() -> None:
    r = Rng(1234)
    xs = [r.gaussian() for _ in range(20000)]
    mean = sum(xs) / len(xs)
    var = sum(x * x for x in xs) / len(xs) - mean * mean
    assert abs(mean) < 0.05
    assert abs(var - 1.0) < 0.1


def test_certain_outcomes_consume_no_draw() -> None:
    r = Rng(42)
    assert r.bernoulli(1.0) is True and r.bernoulli(0.0) is False
    assert r.poisson(0.0) == 0
    assert r.uniform01() == Rng(42).uniform01()


def test_bernoulli_below_poisson_statistics() -> None:
    r = Rng(3)
    n = 20000
    assert sum(r.bernoulli(0.3) for _ in range(n)) / n == pytest.approx(0.3, abs=0.012)
    counts = [0] * 5
    for _ in range(n):
        counts[r.below(5)] += 1
    assert all(c / n == pytest.approx(0.2, abs=0.012) for c in counts)
    # Mean and variance of a Poisson variable are both lambda.
    draws = [r.poisson(2.5) for _ in range(n)]
    mean = sum(draws) / n
    assert mean == pytest.approx(2.5, abs=0.05)
    assert sum((d - mean) ** 2 for d in draws) / n == pytest.approx(2.5, abs=0.12)


def test_substream_golden_and_independence() -> None:
    assert substream(42, Stream.LOOP_TRUE).next_u64() == 0x93BE8420BB55B94C
    assert substream(42, Stream.LOOP_RANDOM).next_u64() == 0x2CE02C4EE4D2EA09
    # Neighbouring seeds share no stream even when seed + k coincides.
    assert substream(41, Stream.LOOP_ALIAS).next_u64() != 0x93BE8420BB55B94C
