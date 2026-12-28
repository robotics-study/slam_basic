#pragma once

// What every estimator of this section does with a frame, whatever map it keeps. C++ mirror
// of python/slam/visual_slam/front_end.py, same operation order.
//
// A stereo camera starts at once. A single camera waits for a second frame with enough
// parallax. From then on each frame is tracked and becomes a keyframe when too few of the
// points of the last keyframe are still seen. The pose of a frame is stored relative to its
// reference keyframe, so a later correction of the keyframes also corrects the frames
// between them (Mur-Artal, Montiel & Tardos, T-RO 31(5), 2015).

#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "slam/core/estimator.hpp"
#include "slam/visual_slam/feature_map.hpp"

namespace slam::visual_slam {

class VisualEstimator : public core::Estimator {
 public:
  explicit VisualEstimator(core::ParamSet params);

  std::set<core::Capability> required_capabilities() const override;
  void update(const core::Step& step, core::TraceRecorder* recorder) override;
  core::EstimateResult finalize(core::TraceRecorder* recorder) override;

  // The camera pose of every step with the latest keyframe poses.
  std::vector<core::Pose3> camera_poses() const;
  const FeatureMap& map() const { return map_; }
  const std::vector<int>& lost() const { return lost_; }

 protected:
  // --- what an estimator adds ---

  // Pose of a frame and its matches with the map, nullopt when it is lost.
  virtual std::optional<Located> track(const std::vector<core::Feature>& features,
                                       const core::Pose3& predicted) = 0;
  // Extends and corrects the map after keyframe k was inserted.
  virtual void grow(int k, core::TraceRecorder* recorder) = 0;

  // --- the common part ---

  virtual void begin();
  core::Pose body(const core::Pose3& camera) const;
  int newest() const { return static_cast<int>(map_.keyframes.size()) - 1; }

  Settings settings_;
  FeatureMap map_;
  core::Rng rng_{0};
  // Per step: reference keyframe (-1 before the map exists) and pose relative to it.
  std::vector<std::pair<int, core::Pose3>> frames_;

 private:
  // Tracks a frame against the map. Returns whether it became a keyframe.
  bool follow(int t, const std::vector<core::Feature>& features, core::TraceRecorder* recorder);
  // The start with a single camera. Returns whether the map now exists.
  bool wait(const core::Step& step);
  // Distance assigned to the first translation of a single camera.
  double length() const;
  void set_frame(int t, int k, const core::Pose3& pose);
  void remember(int t, int k, const core::Pose3& pose);
  core::Pose3 pose_of(int t) const;

  double keyframe_ratio_;
  double first_translation_;
  core::Pose start_;
  core::Pose3 body_camera_;
  core::Pose3 last_;
  core::Pose3 motion_;  // from the previous frame to this
  std::vector<int> lost_;
  std::vector<Frame> waiting_;
  core::Pose odometry_;  // since the first waiting frame
};

}  // namespace slam::visual_slam
