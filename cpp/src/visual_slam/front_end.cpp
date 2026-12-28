#include "slam/visual_slam/front_end.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "slam/core/geometry.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_slam {

using namespace core;

VisualEstimator::VisualEstimator(ParamSet params)
    : Estimator(std::move(params)),
      settings_(Settings::of(params_)),
      keyframe_ratio_(params_.get_float("keyframe_ratio")),
      first_translation_(params_.get_float("first_translation")),
      start_{params_.get_float("x0"), params_.get_float("y0"),
             params_.get_float("theta_deg") * (kPi / 180.0)} {}

std::set<Capability> VisualEstimator::required_capabilities() const {
  std::set<Capability> needed{Capability::CAMERA, Capability::CAMERA_DESCRIPTORS};
  if (settings_.stereo) needed.insert(Capability::CAMERA_STEREO);
  return needed;
}

void VisualEstimator::begin() {
  if (!episode_->body_camera) throw std::invalid_argument(name() + " needs a camera");
  body_camera_ = *episode_->body_camera;
  map_ = FeatureMap(settings_);
  rng_ = Rng(params_.get_int("seed"));
  last_ = compose(lift(start_), body_camera_);
  motion_ = Pose3{};
  frames_.clear();
  lost_.clear();
  waiting_.clear();
  odometry_ = Pose{};
}

void VisualEstimator::update(const Step& step, TraceRecorder* recorder) {
  if (step.t == 0) begin();
  bool inserted = false;
  if (!map_.keyframes.empty()) {
    inserted = follow(step.t, step.features, recorder);
  } else if (settings_.stereo) {
    map_.add_keyframe(step.t, last_, step.features, {});
    map_.add_stereo_points(0);
    remember(step.t, 0, last_);
    inserted = true;
  } else {
    inserted = wait(step);
  }
  if (recorder == nullptr) return;
  recorder->pose_estimated(step.t, body(last_));
  recorder->pose3_estimated(step.t, last_);
  if (inserted) {
    std::vector<std::pair<int, Vec3>> points;
    for (const auto& [id, point] : map_.points) points.emplace_back(id, point.position);
    recorder->points_updated(step.t, points);
  }
}

bool VisualEstimator::follow(int t, const std::vector<Feature>& features,
                             TraceRecorder* recorder) {
  const Pose3 predicted = compose(last_, motion_);
  std::optional<Located> found = track(features, predicted);
  int reference = newest();
  bool insert = false;
  if (!found) {
    lost_.push_back(t);
    found = Located{predicted, {}};
    // One camera cannot extend a map that it does not see, a stereo pair can.
    insert = settings_.stereo;
  } else {
    const std::vector<int>& of = map_.keyframes.back().points;
    const auto known = std::count_if(of.begin(), of.end(), [](int p) { return p >= 0; });
    insert = static_cast<double>(found->matches.size()) <
             keyframe_ratio_ * static_cast<double>(known);
  }
  Pose3 pose = found->pose;
  if (insert) {
    reference = map_.add_keyframe(t, pose, features, found->matches);
    grow(reference, recorder);
    pose = map_.keyframes[static_cast<size_t>(reference)].pose;
  }
  const Pose3 before = pose_of(static_cast<int>(frames_.size()) - 1);
  remember(t, reference, pose);
  // Only two tracked frames measure a motion. Taking it from predicted poses would also feed
  // the rounding errors of the rotation back into it, and they grow exponentially.
  if (lost_.empty() || lost_.back() < t - 1) motion_ = compose(inverse(before), pose);
  return insert;
}

bool VisualEstimator::wait(const Step& step) {
  if (step.has_odom) odometry_ = pose_compose(odometry_, step.odom);
  waiting_.push_back({step.t, step.features});
  const Pose3 origin = last_;
  frames_.emplace_back(-1, origin);
  if (waiting_.size() < 2 || !map_.start_from(waiting_, origin, length(), rng_)) return false;
  for (size_t k = 0; k < waiting_.size(); ++k) {
    set_frame(waiting_[k].step, static_cast<int>(k), map_.keyframes[k].pose);
  }
  last_ = pose_of(step.t);
  motion_ = compose(inverse(pose_of(step.t - 1)), last_);
  return true;
}

double VisualEstimator::length() const {
  if (first_translation_ > 0.0) return first_translation_;
  const Vec3& a = body_camera_.t;
  const Vec3 b = act(lift(odometry_), a);
  return std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[1] - a[1]) * (b[1] - a[1]) +
                   (b[2] - a[2]) * (b[2] - a[2]));
}

void VisualEstimator::set_frame(int t, int k, const Pose3& pose) {
  frames_[static_cast<size_t>(t)] = {
      k, compose(inverse(map_.keyframes[static_cast<size_t>(k)].pose), pose)};
}

void VisualEstimator::remember(int t, int k, const Pose3& pose) {
  frames_.emplace_back(k, pose);
  set_frame(t, k, pose);
  last_ = pose;
}

Pose3 VisualEstimator::pose_of(int t) const {
  const auto& [k, relative] = frames_[static_cast<size_t>(t)];
  if (k < 0) return relative;
  return compose(map_.keyframes[static_cast<size_t>(k)].pose, relative);
}

Pose VisualEstimator::body(const Pose3& camera) const {
  return planar_pose(compose(camera, inverse(body_camera_)));
}

std::vector<Pose3> VisualEstimator::camera_poses() const {
  std::vector<Pose3> out;
  for (size_t t = 0; t < frames_.size(); ++t) out.push_back(pose_of(static_cast<int>(t)));
  return out;
}

EstimateResult VisualEstimator::finalize(TraceRecorder* recorder) {
  EstimateResult result;
  for (const Pose3& pose : camera_poses()) result.poses.push_back(body(pose));
  if (recorder != nullptr) recorder->trajectory_found(result.poses);
  return result;
}

}  // namespace slam::visual_slam
