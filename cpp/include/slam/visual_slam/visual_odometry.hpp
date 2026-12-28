#pragma once

// Feature-based visual odometry with keyframes. C++ mirror of
// python/slam/visual_slam/visual_odometry.py, same operation order.
//
// Every frame is located against the points that the latest keyframes see, with P3P inside
// RANSAC (the 3D-to-2D scheme of Nister, Naroditsky & Bergen, CVPR 2004). When too few of
// these points are still visible, the frame becomes a keyframe, new points are added, and a
// bundle adjustment refines the latest keyframes (Scaramuzza & Fraundorfer, IEEE Robotics &
// Automation Magazine 18(4), 2011, survey such systems). Places seen earlier are not
// recognized, so the error keeps growing.
//
// `camera_mode` = stereo reads the column in the right image, which gives the depth of a
// point from one frame. `monocular` starts from two frames whose distance the images do not
// determine: `first_translation` sets it, and 0 takes it from the wheel odometry between the
// two frames.

#include <optional>
#include <string>
#include <vector>

#include "slam/visual_slam/front_end.hpp"

namespace slam::visual_slam {

class VisualOdometry final : public VisualEstimator {
 public:
  explicit VisualOdometry(core::ParamSet params);
  std::string name() const override { return "visual_odometry"; }

 protected:
  std::optional<Located> track(const std::vector<core::Feature>& features,
                               const core::Pose3& predicted) override;
  void grow(int k, core::TraceRecorder* recorder) override;

 private:
  std::vector<int> latest() const;

  int window_;
};

}  // namespace slam::visual_slam
