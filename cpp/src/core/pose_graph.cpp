#include "slam/core/pose_graph.hpp"

#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"

namespace slam::core {

PoseGraph::PoseGraph(const Pose& start, Matrix odometry, Matrix loop)
    : start_(start), odometry_(std::move(odometry)), loop_(std::move(loop)) {}

void PoseGraph::add_step(const Step& step, TraceRecorder* recorder) {
  poses_.push_back(poses_.empty() ? start_ : pose_compose(poses_.back(), step.odom));
  if (recorder != nullptr) recorder->pose_estimated(step.t, poses_.back());
  if (step.has_odom) add_edge(step.t - 1, step.t, step.odom, recorder);
  for (const LoopClosure& closure : step.loops) add_loop(closure.i, step.t, closure.d, recorder);
}

void PoseGraph::add_edge(int i, int j, const Twist& d, TraceRecorder* recorder) {
  residuals_.push_back(between_residual(i, j, d, odometry_));
  if (recorder != nullptr) recorder->constraint_added(i, j, d);
}

void PoseGraph::add_loop(int i, int j, const Twist& d, TraceRecorder* recorder) {
  loops_.push_back(static_cast<int>(residuals_.size()));
  residuals_.push_back(between_residual(i, j, d, loop_));
  if (recorder != nullptr) recorder->constraint_added(i, j, d, true);
}

std::vector<Variable> PoseGraph::variables() const {
  std::vector<Variable> out;
  for (size_t k = 0; k < poses_.size(); ++k) out.push_back(pose_variable(poses_[k], k == 0));
  return out;
}

std::vector<Pose> PoseGraph::poses_of(const std::vector<Vector>& state) const {
  std::vector<Pose> out;
  for (size_t k = 0; k < poses_.size(); ++k) out.push_back(to_pose(state[k]));
  return out;
}

std::vector<Pose> PoseGraph::solve_weighted(const Options& options, const WeightFn& of_loops,
                                            TraceRecorder* recorder) const {
  const auto weights = [&](int k, const Vector& chi2) {
    Vector mine;
    for (int index : loops_) mine.push_back(chi2[static_cast<size_t>(index)]);
    const Vector w = of_loops(k, mine);
    Vector out(chi2.size(), 1.0);
    for (size_t i = 0; i < loops_.size(); ++i) out[static_cast<size_t>(loops_[i])] = w[i];
    return out;
  };
  const Result result = optimize(variables(), residuals_, options, weights);
  if (recorder != nullptr) {
    emit_iterates(result.history, *recorder, [this](const Iteration& iteration) {
      Vector out;
      for (int k : loops_) out.push_back(iteration.weights[static_cast<size_t>(k)]);
      return out;
    });
  }
  return poses_of(result.state);
}

void PoseGraph::emit_iterates(const std::vector<Iteration>& history, TraceRecorder& recorder,
                              const LoopWeights& loop_weights) const {
  for (const Iteration& iteration : history) {
    if (!iteration.accepted) continue;
    if (loop_weights) {
      recorder.trajectory_found(poses_of(iteration.state), loop_weights(iteration));
    } else {
      recorder.trajectory_found(poses_of(iteration.state));
    }
  }
}

}  // namespace slam::core
