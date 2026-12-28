#pragma once

#include <set>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/core/pose_graph.hpp"
#include "slam/graph_based/branch_and_bound.hpp"
#include "slam/graph_based/submap.hpp"

// cartographer — the 2D system of Hess, Kohler, Rapp & Andor (ICRA 2016), reduced to its
// core. The C++ mirror of python/slam/graph_based/cartographer.py.
//
// - LOCAL: the odometry predicts the pose, and least squares aligns the scan with the older
//   of the two active submaps. The scan is then inserted into both. A submap starts every
//   `submap_scans` scans and is finished after twice as many, so neighbors share half of
//   their scans.
// - LOOP CLOSURE: every scan is searched in the finished submaps that have a scan nearby and
//   were left at least `loop_min_gap` scans ago. Branch and bound finds the best pose in the
//   window, a match above `min_score` is refined by the least squares of the front end and
//   becomes an edge.
// - GLOBAL: the pose graph has one node per scan. An edge joins a scan with the first scan
//   of a submap, whose pose is the frame of that submap. The loss of the loop closures is
//   Huber.
//
// Until the end the reported poses are those of the front end. finalize() solves the graph
// and draws the map again with the corrected poses.

namespace slam::graph_based {

class Cartographer final : public slam::core::Estimator {
 public:
  explicit Cartographer(slam::core::ParamSet params);

  std::string name() const override { return "cartographer"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::BEAM};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

  // Accepted loop closures, before refinement.
  const std::vector<Match>& matches() const { return matches_; }

 private:
  using Scan = std::vector<slam::core::Point>;

  const slam::core::Pose& frame(const Submap& submap) const {
    return graph_.poses()[static_cast<size_t>(submap.first())];
  }
  slam::core::Pose localize(const slam::core::Twist& odom, const Scan& scan) const;
  void insert(int t, const slam::core::Pose& pose, const Scan& scan);
  // Is the pose close to a pose from which the submap was built?
  bool near(const Submap& submap, const slam::core::Pose& pose) const;
  void search_loops(int t, const slam::core::Pose& pose, const Scan& scan,
                    slam::core::TraceRecorder* recorder);

  slam::core::Pose start_;
  slam::core::Matrix prior_;
  double match_sigma_, resolution_, half_extent_;
  int submap_scans_;
  double hit_, miss_;
  bool close_loops_;
  double radius_;
  int min_gap_;
  Window window_;
  int depth_;
  double min_score_, huber_;
  slam::core::PoseGraph graph_;
  slam::core::Options options_;
  std::vector<Submap> active_;
  std::vector<std::pair<Submap, ScorePyramid>> finished_;
  std::vector<Scan> scans_;
  std::vector<double> map_;  // log-odds on the raster of the scenario
  std::vector<Match> matches_;
};

}  // namespace slam::graph_based
