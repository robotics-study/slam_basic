#pragma once

#include <set>
#include <string>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/least_squares.hpp"

// graphslam — GraphSLAM (Thrun & Montemerlo, IJRR 2006): the full SLAM posterior over the
// whole trajectory and all landmarks as one sparse least squares problem. The C++ mirror of
// python/slam/graph_based/graphslam.py.
//
// The negative log posterior is a sum with one term per factor: a prior on the first pose,
// one factor per odometry command and one per range-bearing observation. Correspondences
// are given. finalize solves the normal equations with the landmarks eliminated first: no
// two landmarks share a factor, so their part of the information matrix is block diagonal,
// and eliminating them leaves the reduced system over the poses that GraphSLAM solves.

namespace slam::graph_based {

class GraphSlam final : public slam::core::Estimator {
 public:
  explicit GraphSlam(slam::core::ParamSet params);

  std::string name() const override { return "graphslam"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LANDMARKS};
  }
  // Extend the graph; the initial guess is dead reckoning and, for a landmark, its first
  // observation placed at that pose.
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  struct Observation {
    int t = 0;
    int slot = 0;
    double range = 0.0;
    double bearing = 0.0;
  };

  int slot_of(const slam::core::LandmarkObs& obs, const slam::core::Pose& pose);
  // Landmark estimates of a solver state, ascending id, without sigmas.
  std::vector<slam::core::LandmarkEstimate> landmarks_of(
      const std::vector<slam::core::Vector>& state) const;
  std::vector<slam::core::Pose> poses_of(const std::vector<slam::core::Vector>& state) const;

  slam::core::Pose start_;
  slam::core::Matrix prior_, motion_, sensor_;
  slam::core::Options options_;
  std::vector<slam::core::Pose> poses_;
  std::vector<slam::core::Point> landmarks_;  // initial guesses, in order of first observation
  std::vector<int> ids_;
  // The variable index of a landmark is only known once the number of poses is.
  std::vector<Observation> observations_;
  std::vector<slam::core::Residual> odometry_;
};

}  // namespace slam::graph_based
