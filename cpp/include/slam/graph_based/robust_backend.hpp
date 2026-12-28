#pragma once

#include <functional>
#include <set>
#include <string>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/pose_graph.hpp"
#include "slam/graph_based/pairwise_consistency.hpp"

// robust_backend — pose graph optimization that survives wrong loop closures. The C++
// mirror of python/slam/graph_based/robust_backend.py.
//
// The graph and the solver are those of Sparse Pose Adjustment. What changes is the
// treatment of the loop closures; odometry keeps the quadratic loss, because it contains no
// outliers.
//
//   quadratic    no protection (the baseline)
//   huber        M-estimator with a convex loss
//   cauchy       M-estimator with a redescending influence function
//   switchable   switchable constraints (Suenderhauf & Protzel, IROS 2012)
//   dcs          dynamic covariance scaling (Agarwal et al., ICRA 2013)
//   max_mixture  max-mixture with a null hypothesis (Olson & Agarwal, IJRR 2013)
//   gnc          truncated least squares by graduated non-convexity (Yang et al., RA-L 2020)
//   pcm          pairwise consistent measurement set maximization (Mangelson et al., 2018)

namespace slam::graph_based {

class RobustBackend final : public slam::core::Estimator {
 public:
  explicit RobustBackend(slam::core::ParamSet params);

  std::string name() const override { return "robust_backend"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LOOP_CLOSURES};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  // Weights of the loop closures from the linearization index and their chi2.
  slam::core::WeightFn loop_weights() const;
  // Weights of all residuals: 1 for odometry, `of_loops` for loop closures.
  slam::core::WeightFn on_loops(slam::core::WeightFn of_loops) const;
  // One switch variable s per loop closure: its error is scaled by s, and a prior
  // (1 - s)^2 threshold pulls s towards 1.
  slam::core::EstimateResult solve_switchable(slam::core::TraceRecorder* recorder) const;

  slam::core::PoseGraph graph_;
  slam::core::Matrix odometry_covariance_;
  slam::core::Matrix loop_information_, loop_covariance_;
  std::string method_;
  double threshold_, null_weight_, null_scale_;
  slam::core::Options options_;
  std::vector<slam::core::Twist> odometry_;
  std::vector<Loop> loops_;
};

}  // namespace slam::graph_based
