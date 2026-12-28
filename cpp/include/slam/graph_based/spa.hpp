#pragma once

#include <set>
#include <string>

#include "slam/core/estimator.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/pose_graph.hpp"

// spa — Sparse Pose Adjustment (Konolige, Grisetti, Kümmerle, Burgard, Limketkai &
// Vincent, IROS 2010): nonlinear least squares over the poses of the whole trajectory.
// The C++ mirror of python/slam/graph_based/spa.py.
//
// Nodes are the poses of all steps, edges are relative poses: the odometry between
// consecutive steps and the loop closures the front end reports. finalize minimizes the
// sum of squared Mahalanobis errors of all edges on the sparse normal equations. The first
// pose is held fixed, which removes the three-dimensional null space of the information
// matrix. The loop closures are inputs, and this estimator trusts every one of them.

namespace slam::graph_based {

class Spa final : public slam::core::Estimator {
 public:
  explicit Spa(slam::core::ParamSet params);

  std::string name() const override { return "spa"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LOOP_CLOSURES};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  slam::core::PoseGraph graph_;
  slam::core::Options options_;
};

}  // namespace slam::graph_based
