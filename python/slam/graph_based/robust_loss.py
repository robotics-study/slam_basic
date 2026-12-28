"""Weights that a robust back end gives to a loop closure, as functions of its squared
Mahalanobis error chi2 = e' Omega e (iteratively reweighted least squares).

For a loss rho(chi2) the weight is the derivative rho'(chi2): with the weights frozen,
the weighted least squares problem has the same gradient as sum rho(chi2). `threshold`
is in units of chi2 everywhere, so one quantile of the chi-square distribution serves
all losses.
"""

from __future__ import annotations

import math

# Growth of the control parameter per iteration (Yang et al., RA-L 2020, Remark 5).
GNC_FACTOR = 1.4


def huber(chi2: float, threshold: float) -> float:
    """rho = chi2 up to the threshold, 2 sqrt(threshold chi2) - threshold beyond."""
    return 1.0 if chi2 <= threshold else math.sqrt(threshold / chi2)


def cauchy(chi2: float, threshold: float) -> float:
    """rho = threshold log(1 + chi2 / threshold)."""
    return threshold / (threshold + chi2)


def dynamic_covariance_scaling(chi2: float, threshold: float) -> float:
    """s^2 with s = min(1, 2 Phi / (Phi + chi2)) (Agarwal et al., ICRA 2013)."""
    s = min(1.0, 2.0 * threshold / (threshold + chi2))
    return s * s


def max_mixture(chi2: float, null_weight: float, null_scale: float) -> float:
    """Scale of the information of the more likely component (Olson & Agarwal, 2013).

    The null hypothesis has the same mean and the information scaled by `null_scale`.
    Twice the negative logarithm of a component is chi2 - 2 log w - log det Omega, and
    scaling a 3 x 3 information by s lowers log det by -3 log s."""
    inlier = chi2 - 2.0 * math.log(1.0 - null_weight)
    null = null_scale * chi2 - 2.0 * math.log(null_weight) - 3.0 * math.log(null_scale)
    return 1.0 if inlier <= null else null_scale


class GraduatedNonConvexity:
    """Truncated least squares approached from a convex surrogate (Yang et al., 2020).

    The control parameter mu starts where the surrogate is convex for the largest error of
    the unweighted solution and grows geometrically towards the truncated quadratic."""

    def __init__(self, threshold: float) -> None:
        self._threshold = threshold
        self._mu: float | None = None

    def weights(self, k: int, chi2: list[float]) -> list[float]:
        """Weights for linearization k. The first solve is unweighted."""
        if k == 0:
            return [1.0] * len(chi2)
        if k == 1:
            excess = 2.0 * max(chi2, default=0.0) - self._threshold
            # Without excess every error is below the threshold and nothing is rejected.
            self._mu = self._threshold / excess if excess > 0.0 else None
        elif self._mu is not None:
            self._mu *= GNC_FACTOR
        mu = self._mu
        return [1.0 if mu is None else self.weight(c, mu) for c in chi2]

    def weight(self, chi2: float, mu: float) -> float:
        if chi2 <= mu / (mu + 1.0) * self._threshold:
            return 1.0
        if chi2 >= (mu + 1.0) / mu * self._threshold:
            return 0.0
        return math.sqrt(self._threshold / chi2 * mu * (mu + 1.0)) - mu
