"""core.stats tests — the inverse normal CDF's fixed-order contract.

inv_norm_cdf is Acklam's rational approximation and its branch structure IS the
contract: lower tail (p < 0.02425) and upper tail (p > 1 − 0.02425) are rational
functions of sqrt(−2 log p), the central region a rational function of q = p − 0.5.
The approximation is accurate to |relative error| < 1.15e-9 by construction — pinned
here against table values (Φ⁻¹(0.975) = 1.9599639845400536, Φ⁻¹(0.99) =
2.3263478740408408). Because the central branch is a rational function of q with
both subtractions exact (Sterbenz for p in [0.5, 0.75]), inv(1 − p) == −inv(p) holds
BIT-IDENTICALLY there — and since both languages call the same libSystem log/sqrt on
identical doubles, every pinned value below is bit-identical across Python and C++.
"""

import math
from itertools import pairwise

import pytest

from slam.core.stats import chi2_cdf, chi2_quantile, inv_norm_cdf, normal_cdf


def test_central_branch_is_exact_at_half_and_symmetric() -> None:
    """p = 0.5 lands exactly on q = p − 0.5 = 0 → the rational returns exactly +0.0;
    and for central samples the sign flip is bit-exact, not merely close."""
    assert inv_norm_cdf(0.5) == 0.0
    for p in (0.5, 0.55, 0.6, 0.65, 0.7, 0.75):
        # Bit-identical symmetry: q flips sign exactly (both subtractions exact),
        # r = q·q is identical, so the rational evaluates to the exact negation.
        assert inv_norm_cdf(1.0 - p) == -inv_norm_cdf(p)


def test_pinned_values_match_the_tables_within_the_claimed_bound() -> None:
    """The values the KLD bound actually consumes (δ = 0.01 → z_q = Φ⁻¹(0.99)) and
    one central-branch pin, each against its table value; the approximation's claimed
    |relative error| < 1.15e-9 shows up here as an absolute diff well under 2e-9."""
    assert inv_norm_cdf(0.975) == 1.959963986120195  # true: 1.9599639845400536
    assert abs(inv_norm_cdf(0.975) - 1.9599639845400536) < 2e-9
    assert inv_norm_cdf(0.99) == 2.326347874388028  # true: 2.3263478740408408
    assert abs(inv_norm_cdf(0.99) - 2.3263478740408408) < 1e-9


def test_tails_and_monotonicity() -> None:
    """Both tail branches (p < P_LOW and p > 1 − P_LOW) pin to exact doubles, and the
    whole function is non-decreasing on a coarse grid across all three branches."""
    assert inv_norm_cdf(0.001) == -3.090232304709404
    assert inv_norm_cdf(0.999) == 3.090232304709404
    xs = [i / 100 for i in range(1, 100)]
    ys = [inv_norm_cdf(p) for p in xs]
    assert all(y1 <= y2 for y1, y2 in pairwise(ys))


def test_normal_cdf_matches_erfc_in_both_tails() -> None:
    for i in range(-800, 801, 7):
        z = i / 100
        assert normal_cdf(z) == pytest.approx(0.5 * math.erfc(-z / math.sqrt(2.0)), rel=1e-12)


def test_chi2_cdf_matches_its_closed_forms() -> None:
    """dof 2 is an exponential, dof 4 an Erlang, dof 1 a squared normal distribution."""
    assert chi2_cdf(0.0, 3) == 0.0
    for x in (0.01, 0.5, 1.0, 3.0, 8.0, 20.0, 60.0):
        assert chi2_cdf(x, 2) == pytest.approx(1.0 - math.exp(-0.5 * x), abs=1e-14)
        erlang = 1.0 - math.exp(-0.5 * x) * (1.0 + 0.5 * x)
        assert chi2_cdf(x, 4) == pytest.approx(erlang, abs=1e-14)
        assert chi2_cdf(x, 1) == pytest.approx(math.erf(math.sqrt(0.5 * x)), abs=1e-14)


def test_chi2_quantile_inverts_the_cdf() -> None:
    for dof in (1, 2, 3, 6, 150, 1000):
        for p in (0.025, 0.5, 0.95, 0.999):
            assert chi2_cdf(chi2_quantile(p, dof), dof) == pytest.approx(p, abs=1e-12)
    assert chi2_quantile(0.0, 3) == 0.0
    assert chi2_quantile(0.95, 2) == pytest.approx(-2.0 * math.log(0.05), rel=1e-14)
    with pytest.raises(ValueError, match="dof"):
        chi2_cdf(1.0, 0)
    with pytest.raises(ValueError, match="p must be"):
        chi2_quantile(1.0, 3)


def test_pinned_cdf_values() -> None:
    assert (normal_cdf(1.0), normal_cdf(-3.0)) == (0.841344746068543, 0.0013498980316300937)
    assert chi2_cdf(4.0, 3) == 0.7385358700508895
    assert (chi2_quantile(0.95, 3), chi2_quantile(0.975, 150)) == (
        7.814727903251176, 185.8004470037935,
    )  # fmt: skip
