#include "slam/core/stats.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

// Bit-identical mirror of the Python module: std::log/std::sqrt bind to the same
// libSystem scalar _log / hardware sqrtsd that CPython's math.log/math.sqrt call —
// no dlsym routing needed (the pair-fold hazard is sin/cos only, see core/libm.hpp).

namespace slam::core {

namespace {

struct Tails {
  double lower;
  double upper;
};

// Regularized incomplete gamma functions (P, Q) at a = half_dof / 2, with P + Q = 1. The
// series converges fast for x < a + 1, the continued fraction (modified Lentz) for larger
// x. Each returns the smaller tail directly, so no digits cancel there.
Tails incomplete_gamma(int half_dof, double x) {
  if (x <= 0.0) return {0.0, 1.0};
  const double a = 0.5 * half_dof;
  // ln Gamma(a) by recurrence from Gamma(1/2) = sqrt(pi) and Gamma(1) = 1.
  const bool odd = half_dof % 2 != 0;
  double log_gamma = odd ? 0.5 * std::log(3.14159265358979323846) : 0.0;
  for (double k = odd ? 0.5 : 1.0; k < a; k += 1.0) log_gamma += std::log(k);
  const double scale = std::exp(a * std::log(x) - x - log_gamma);
  if (x < a + 1.0) {
    double term = 1.0 / a;
    double total = term;
    double n = a;
    while (term > 1e-17 * total) {
      n += 1.0;
      term *= x / n;
      total += term;
    }
    return {scale * total, 1.0 - scale * total};
  }
  double b = x + 1.0 - a;
  double d = 1.0 / b;
  double c = std::numeric_limits<double>::infinity();
  double value = d;
  double i = 0.0;
  double change = 0.0;
  while (std::abs(change - 1.0) > 1e-15) {
    i += 1.0;
    const double numerator = i * (a - i);
    b += 2.0;
    d = 1.0 / (numerator * d + b);
    c = b + numerator / c;
    change = c * d;
    value *= change;
  }
  return {1.0 - scale * value, scale * value};
}

}  // namespace

double inv_norm_cdf(double p) {
  if (p < kPLow) {
    const double q = std::sqrt(-2.0 * std::log(p));
    return (((((kC1 * q + kC2) * q + kC3) * q + kC4) * q + kC5) * q + kC6) /
           ((((kD1 * q + kD2) * q + kD3) * q + kD4) * q + 1.0);
  }
  if (p > 1.0 - kPLow) {
    const double q = std::sqrt(-2.0 * std::log(1.0 - p));
    // Python's `-num / den` is (-num)/den — sign-symmetric division makes this exact.
    return -(((((kC1 * q + kC2) * q + kC3) * q + kC4) * q + kC5) * q + kC6) /
           ((((kD1 * q + kD2) * q + kD3) * q + kD4) * q + 1.0);
  }
  const double q = p - 0.5;
  const double r = q * q;
  return (((((kA1 * r + kA2) * r + kA3) * r + kA4) * r + kA5) * r + kA6) * q /
         (((((kB1 * r + kB2) * r + kB3) * r + kB4) * r + kB5) * r + 1.0);
}

double normal_cdf(double z) {
  const double tail = 0.5 * incomplete_gamma(1, 0.5 * z * z).upper;
  return z < 0.0 ? tail : 1.0 - tail;
}

double chi2_cdf(double x, int dof) {
  if (dof < 1) {
    throw std::invalid_argument("chi2_cdf: dof must be at least 1, got " + std::to_string(dof));
  }
  return incomplete_gamma(dof, 0.5 * x).lower;
}

double chi2_quantile(double p, int dof) {
  if (!(p >= 0.0 && p < 1.0)) {
    throw std::invalid_argument("chi2_quantile: p must be in [0, 1), got " + std::to_string(p));
  }
  double lo = 0.0;
  double hi = dof;
  while (chi2_cdf(hi, dof) < p) hi *= 2.0;
  while (true) {
    const double mid = 0.5 * (lo + hi);
    if (mid <= lo || mid >= hi) return lo;
    (chi2_cdf(mid, dof) < p ? lo : hi) = mid;
  }
}

}  // namespace slam::core
