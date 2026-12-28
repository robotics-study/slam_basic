#pragma once

#include <functional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/trace.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// The pose graph a back end optimizes: one node per step, one edge per relative pose.
// The C++ mirror of python/slam/core/pose_graph.py. It turns the step stream into
// variables and residuals and does not choose how to minimize them. The initial guess of
// each node is dead reckoning, i.e. the odometry composed from the known start pose.
class PoseGraph {
 public:
  // Reads the weight of every loop closure from an iterate.
  using LoopWeights = std::function<std::vector<double>(const Iteration&)>;

  PoseGraph(const Pose& start, Matrix odometry, Matrix loop);

  // Node t, the odometry edge (t-1, t) and the loop closures that arrived at t.
  void add_step(const Step& step, TraceRecorder* recorder);

  // The nodes, the first one fixed: the edges alone leave the gauge free.
  std::vector<Variable> variables() const;

  // One trajectory per iterate, the initial guess first. Rejected trial steps leave the
  // state unchanged and are not repeated. A back end that never changes the weights of the
  // loop closures passes no `loop_weights`.
  void emit_iterates(const std::vector<Iteration>& history, TraceRecorder& recorder,
                     const LoopWeights& loop_weights = nullptr) const;

  // The first poses.size() blocks of a solver state as poses.
  std::vector<Pose> poses_of(const std::vector<Vector>& state) const;

  const std::vector<Residual>& residuals() const { return residuals_; }
  // Positions of the loop closures in residuals().
  const std::vector<int>& loops() const { return loops_; }
  int size() const { return static_cast<int>(poses_.size()); }

 private:
  Pose start_;
  Matrix odometry_;
  Matrix loop_;
  std::vector<Pose> poses_;
  std::vector<Residual> residuals_;
  std::vector<int> loops_;
};

}  // namespace slam::core
