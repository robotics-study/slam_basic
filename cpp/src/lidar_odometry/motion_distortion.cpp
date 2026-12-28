#include "slam/lidar_odometry/motion_distortion.hpp"

#include <cmath>

namespace slam::lidar_odometry {

using core::Pose3;
using core::PoseAt;
using core::Spline;
using core::Vec3;
using core::Vec6;

std::optional<Correction> parse_correction(std::string_view name) {
  if (name == "none") return Correction::kNone;
  if (name == "previous") return Correction::kPrevious;
  if (name == "current") return Correction::kCurrent;
  if (name == "gyro") return Correction::kGyro;
  return std::nullopt;
}

std::pair<double, double> coefficients(Correction method, double offset, double period) {
  if (method == Correction::kNone) return {-offset, -0.5 * offset * offset};
  if (method == Correction::kPrevious) return {0.0, -0.5 * offset * (offset + 3.0 * period)};
  return {0.0, -0.5 * offset * (offset + period)};
}

Vec6 body_velocity(const core::MotionState& state) {
  const Vec3 v = core::rotate(core::transpose(state.pose.r), state.velocity);
  const Vec3& w = state.angular_rate;
  return {v[0], v[1], v[2], w[0], w[1], w[2]};
}

Vec6 velocity_rate(const Spline& trajectory, double time, double period) {
  const Vec6 a = body_velocity(trajectory.state(time - period));
  const Vec6 b = body_velocity(trajectory.state(time));
  Vec6 rate{};
  for (std::size_t k = 0; k < rate.size(); ++k) rate[k] = (b[k] - a[k]) / period;
  return rate;
}

Vec3 applied(const Vec6& xi, const Vec3& p) {
  return {xi[0] + xi[4] * p[2] - xi[5] * p[1], xi[1] + xi[5] * p[0] - xi[3] * p[2],
          xi[2] + xi[3] * p[1] - xi[4] * p[0]};
}

PoseAt true_pose(const Spline& trajectory, double time) {
  return [&trajectory, time, back = core::inverse(trajectory.pose(time))](double offset) {
    return core::compose(back, trajectory.pose(time + offset));
  };
}

Pose3 motion(const Spline& trajectory, double time, double period) {
  return core::inverse(true_pose(trajectory, time)(-period));
}

PoseAt correction(Correction method, const Spline& trajectory, double time, double period,
                  const std::vector<core::ImuSample>& samples, const Vec3& bias) {
  if (method == Correction::kNone) return [](double) { return Pose3{core::kIdentity, {}}; };
  if (method == Correction::kCurrent) {
    return core::constant_velocity(motion(trajectory, time, period), period);
  }
  const Pose3 previous = motion(trajectory, time - period, period);
  if (method == Correction::kPrevious) return core::constant_velocity(previous, period);
  return core::integrated_gyro(samples, time, bias, previous, period);
}

Corrected corrected(const std::vector<Vec3>& points, const std::vector<double>& offset,
                    const PoseAt& pose_at, const PoseAt& truth) {
  Corrected out;
  out.points = core::deskew(points, offset, pose_at);
  const std::vector<Vec3> right = core::deskew(points, offset, truth);
  double total = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double x = out.points[i][0] - right[i][0];
    const double y = out.points[i][1] - right[i][1];
    const double z = out.points[i][2] - right[i][2];
    const double square = x * x + y * y + z * z;
    total += square;
    out.errors.push_back(std::sqrt(square));
  }
  if (!points.empty()) out.rms = std::sqrt(total / static_cast<double>(points.size()));
  return out;
}

}  // namespace slam::lidar_odometry
