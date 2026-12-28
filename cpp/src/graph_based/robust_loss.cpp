#include "slam/graph_based/robust_loss.hpp"

#include <algorithm>
#include <cmath>

namespace slam::graph_based {

double huber(double chi2, double threshold) {
  return chi2 <= threshold ? 1.0 : std::sqrt(threshold / chi2);
}

double cauchy(double chi2, double threshold) { return threshold / (threshold + chi2); }

double dynamic_covariance_scaling(double chi2, double threshold) {
  const double s = std::min(1.0, 2.0 * threshold / (threshold + chi2));
  return s * s;
}

double max_mixture(double chi2, double null_weight, double null_scale) {
  const double inlier = chi2 - 2.0 * std::log(1.0 - null_weight);
  const double null = null_scale * chi2 - 2.0 * std::log(null_weight) - 3.0 * std::log(null_scale);
  return inlier <= null ? 1.0 : null_scale;
}

slam::core::Vector GraduatedNonConvexity::weights(int k, const slam::core::Vector& chi2) {
  slam::core::Vector out(chi2.size(), 1.0);
  if (k == 0) return out;
  if (k == 1) {
    double largest = 0.0;
    for (double c : chi2) largest = std::max(largest, c);
    const double excess = 2.0 * largest - threshold_;
    // Without excess every error is below the threshold and nothing is rejected.
    mu_.reset();
    if (excess > 0.0) mu_ = threshold_ / excess;
  } else if (mu_) {
    *mu_ *= kGncFactor;
  }
  if (mu_) {
    for (size_t i = 0; i < chi2.size(); ++i) out[i] = weight(chi2[i], *mu_);
  }
  return out;
}

double GraduatedNonConvexity::weight(double chi2, double mu) const {
  if (chi2 <= mu / (mu + 1.0) * threshold_) return 1.0;
  if (chi2 >= (mu + 1.0) / mu * threshold_) return 0.0;
  return std::sqrt(threshold_ / chi2 * mu * (mu + 1.0)) - mu;
}

}  // namespace slam::graph_based
