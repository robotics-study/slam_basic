#pragma once

#include <vector>

#include "slam/core/types.hpp"

namespace slam::core {

// A smooth body trajectory in SE(3) with a time axis (spec/data_formats.md, "spline
// trajectory"). A uniform cubic B-spline over the six coordinates (x, y, z, roll, pitch, yaw)
// is twice continuously differentiable, so velocity, acceleration and angular rate exist
// everywhere and are evaluated in closed form. The map from the three angles and their rates
// to rotation and body rate has no singularity; only its inverse has.

// The body at one instant: pose, velocity and acceleration in world axes, angular rate in
// body axes.
struct MotionState {
  Pose3 pose;
  Vec3 velocity{};
  Vec3 acceleration{};
  Vec3 angular_rate{};
};

// The trajectory of a `spline:` block. Times run from 0 to duration() seconds.
class Spline {
 public:
  explicit Spline(const SplineConfig& config);

  double duration() const { return duration_; }
  double tick() const { return tick_; }
  int steps() const { return steps_; }  // both ends count
  // Time of step t.
  double stamp(int t) const { return static_cast<double>(t) * tick_; }

  Pose3 pose(double time) const;
  // The pose seen from above: (x, y, yaw).
  Pose planar_pose(double time) const;
  MotionState state(double time) const;

 private:
  using Basis = Vec3 (*)(double);
  // The six coordinates weighted by `basis`. Only differences to c1 enter, so four equal
  // control points give exactly their value, and exactly zero derivatives; `about` adds the
  // value of c1 itself.
  Vec6 blend(double time, Basis basis, bool about) const;

  double tick_;
  double knot_;
  std::vector<Vec6> control_;  // angles in radians
  double duration_;
  int steps_;
};

}  // namespace slam::core
