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
  if (step.has_odom) {
    residuals_.push_back(between_residual(step.t - 1, step.t, step.odom, odometry_));
    if (recorder != nullptr) recorder->constraint_added(step.t - 1, step.t, step.odom);
  }
  for (const LoopClosure& closure : step.loops) {
    loops_.push_back(static_cast<int>(residuals_.size()));
    residuals_.push_back(between_residual(closure.i, step.t, closure.d, loop_));
    if (recorder != nullptr) recorder->constraint_added(closure.i, step.t, closure.d, true);
  }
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
