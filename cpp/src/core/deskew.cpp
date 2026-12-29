#include "slam/core/deskew.hpp"

#include <utility>

#include "slam/core/se3.hpp"

namespace slam::core {

namespace {

Rotation turned_by(const Vec3& rate, double dt) {
  return so3_exp({rate[0] * dt, rate[1] * dt, rate[2] * dt});
}

// The interval that ends at a sample: its rate, its end and the rotation there.
struct Interval {
  Vec3 rate{};
  double end = 0.0;
  Rotation r = kIdentity;
};

// The motion of the interval that ends at a sample, its end and the state there.
struct Leg {
  Motion motion;
  double end = 0.0;
  NavState state;
};

// The interval that holds `offset`; `all` is ordered from the latest to the earliest.
template <typename T>
const T& holding(const std::vector<T>& all, double offset) {
  std::size_t k = 0;
  while (k + 1 < all.size() && offset <= all[k + 1].end) ++k;
  return all[k];
}

}  // namespace

std::vector<Vec3> deskew(const std::vector<Vec3>& points, const std::vector<double>& offset,
                         const PoseAt& pose_at) {
  std::vector<Vec3> out;
  out.reserve(points.size());
  Pose3 pose;
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (i == 0 || offset[i] != offset[i - 1]) pose = pose_at(offset[i]);
    out.push_back(act(pose, points[i]));
  }
  return out;
}

PoseAt constant_velocity(const Pose3& motion, double period) {
  const auto [rho, phi] = se3_log(motion);
  return [rho = rho, phi = phi, period](double offset) {
    const double s = offset / period;
    return se3_exp({s * rho[0], s * rho[1], s * rho[2]}, {s * phi[0], s * phi[1], s * phi[2]});
  };
}

Pose3 first_motion(const StartState& start, double period) {
  const Vec3 v = rotate(transpose(start.pose.r), start.velocity);
  const Vec3& w = start.angular_rate;
  return se3_exp({period * v[0], period * v[1], period * v[2]},
                 {period * w[0], period * w[1], period * w[2]});
}

PoseAt integrated_gyro(const std::vector<ImuSample>& samples, double stamp, const Vec3& bias,
                       const Pose3& previous, double period) {
  std::vector<Interval> intervals;  // latest first
  Rotation turn = kIdentity;
  for (int k = static_cast<int>(samples.size()) - 1; k >= 0; --k) {
    const Vec3& later = samples[k].gyro;
    const Vec3& earlier = k > 0 ? samples[k - 1].gyro : later;
    const Vec3 rate{0.5 * (later[0] + earlier[0]) - bias[0],
                    0.5 * (later[1] + earlier[1]) - bias[1],
                    0.5 * (later[2] + earlier[2]) - bias[2]};
    intervals.push_back({rate, samples[k].stamp - stamp, turn});
    if (k > 0) turn = multiply(turn, turned_by(rate, samples[k - 1].stamp - samples[k].stamp));
  }
  const auto rotation_at = [intervals = std::move(intervals)](double offset) {
    const Interval& in = holding(intervals, offset);
    return multiply(in.r, turned_by(in.rate, offset - in.end));
  };
  // Displacement over -period in the frame at the start of this sweep, then in the frame at its
  // end.
  const Vec3 back = rotate(rotation_at(-period), inverse(previous).t);
  return [rotation_at, back, period](double offset) {
    const double s = -offset / period;
    return Pose3{rotation_at(offset), {s * back[0], s * back[1], s * back[2]}};
  };
}

PoseAt backward_propagation(const std::vector<ImuSample>& samples, const NavState& end,
                            const ImuBias& bias, const Vec3& gravity) {
  const Rotation back = transpose(end.r);
  const Vec3 pull = rotate(back, gravity);
  std::vector<Leg> legs;  // latest first
  NavState state{kIdentity, {}, rotate(back, end.v)};
  for (int k = static_cast<int>(samples.size()) - 1; k >= 0; --k) {
    const Motion motion = unbiased_mean(samples[k > 0 ? k - 1 : 0], samples[k], bias);
    legs.push_back({motion, samples[k].stamp - samples.back().stamp, state});
    if (k > 0) state = advance(state, motion, pull, samples[k - 1].stamp - samples[k].stamp);
  }
  return [legs = std::move(legs), pull](double offset) {
    const Leg& leg = holding(legs, offset);
    const NavState at = advance(leg.state, leg.motion, pull, offset - leg.end);
    return Pose3{at.r, at.p};
  };
}

}  // namespace slam::core
