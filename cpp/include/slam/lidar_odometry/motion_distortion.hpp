#pragma once

#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "slam/core/deskew.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/trajectory.hpp"
#include "slam/core/types.hpp"

namespace slam::lidar_odometry {

// Motion distortion of a LiDAR sweep: the error that is left after each way to correct it.
// Mirrors python/slam/lidar_odometry/motion_distortion.py.
//
// With the body velocity xi at the end of a sweep of length D and its rate of change dxi, a
// return measured at the offset d (-D <= d <= 0) belongs at Exp(d xi + d^2/2 dxi) p. To the
// first order in the motion the errors are
//   none       -d xi - d^2/2 dxi
//   previous   -d (d + 3 D) / 2 dxi   (the mean velocity of the sweep before)
//   current    -d (d + D) / 2 dxi     (the mean velocity of this sweep)
// applied to p, where (rho, phi) applied to p is rho + phi x p.
enum class Correction { kNone, kPrevious, kCurrent, kGyro };

// "none", "previous", "current" or "gyro"; empty for anything else.
std::optional<Correction> parse_correction(std::string_view name);

// Factors of xi and of dxi in the first-order error of a constant-velocity correction.
std::pair<double, double> coefficients(Correction method, double offset, double period);

// (v, w): the velocity in body axes and the angular rate.
core::Vec6 body_velocity(const core::MotionState& state);
// The mean rate of change of the body velocity during the sweep that ends at `time`.
core::Vec6 velocity_rate(const core::Spline& trajectory, double time, double period);
// rho + phi x p.
core::Vec3 applied(const core::Vec6& xi, const core::Vec3& p);

// The pose at an offset in the body frame at `time`, known only in simulation. `trajectory`
// must outlive the result.
core::PoseAt true_pose(const core::Spline& trajectory, double time);
// The true motion within `period` before `time`, which a perfect registration returns.
core::Pose3 motion(const core::Spline& trajectory, double time, double period);

// The correction of the sweep that ends at `time`, given the true motion of the sweep it takes
// its velocity from. `samples` cover the sweep, and `bias` is subtracted from them.
core::PoseAt correction(Correction method, const core::Spline& trajectory, double time,
                        double period, const std::vector<core::ImuSample>& samples,
                        const core::Vec3& bias);

struct Corrected {
  std::vector<core::Vec3> points;
  std::vector<double> errors;  // distance of every point from where it belongs
  double rms = 0.0;
};

// Correct `points`, given in the body frame at their own time, and compare them with the
// correction by the true motion.
Corrected corrected(const std::vector<core::Vec3>& points, const std::vector<double>& offset,
                    const core::PoseAt& pose_at, const core::PoseAt& truth);

}  // namespace slam::lidar_odometry
