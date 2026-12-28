#pragma once

#include <optional>

#include "slam/core/least_squares.hpp"

// Weights that a robust back end gives to a loop closure, as functions of its squared
// Mahalanobis error chi2 = e' Omega e (iteratively reweighted least squares). The C++
// mirror of python/slam/graph_based/robust_loss.py.
//
// For a loss rho(chi2) the weight is the derivative rho'(chi2): with the weights frozen,
// the weighted least squares problem has the same gradient as sum rho(chi2). `threshold`
// is in units of chi2 everywhere.

namespace slam::graph_based {

// Growth of the control parameter per iteration (Yang et al., RA-L 2020, Remark 5).
inline constexpr double kGncFactor = 1.4;

// rho = chi2 up to the threshold, 2 sqrt(threshold chi2) - threshold beyond.
double huber(double chi2, double threshold);
// rho = threshold log(1 + chi2 / threshold).
double cauchy(double chi2, double threshold);
// s^2 with s = min(1, 2 Phi / (Phi + chi2)) (Agarwal et al., ICRA 2013).
double dynamic_covariance_scaling(double chi2, double threshold);
// Scale of the information of the more likely component (Olson & Agarwal, 2013). The null
// hypothesis has the same mean and the information scaled by `null_scale`.
double max_mixture(double chi2, double null_weight, double null_scale);

// Truncated least squares approached from a convex surrogate (Yang et al., 2020). The
// control parameter mu starts where the surrogate is convex for the largest error of the
// unweighted solution and grows geometrically towards the truncated quadratic.
class GraduatedNonConvexity {
 public:
  explicit GraduatedNonConvexity(double threshold) : threshold_(threshold) {}

  // Weights for linearization k. The first solve is unweighted.
  slam::core::Vector weights(int k, const slam::core::Vector& chi2);
  double weight(double chi2, double mu) const;

 private:
  double threshold_;
  std::optional<double> mu_;
};

}  // namespace slam::graph_based
