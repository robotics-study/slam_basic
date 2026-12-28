#include "slam/core/imu.hpp"

#include <cmath>

#include "slam/core/se3.hpp"

namespace slam::core {
namespace {

Vec3 add(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }

}  // namespace

Vec3 specific_force(const MotionState& state, double gravity) {
  const Vec3& a = state.acceleration;
  return rotate(transpose(state.pose.r), {a[0], a[1], a[2] + gravity});
}

ImuSimulator::ImuSimulator(const ImuConfig& config, const Spline& trajectory, long long seed)
    : config_(config),
      trajectory_(trajectory),
      rng_(substream(seed, Stream::IMU)),
      gyro_bias_(config.gyro_bias),
      accel_bias_(config.accel_bias) {
  double root_dt = std::sqrt(trajectory.tick() / static_cast<double>(config.per_tick));
  gyro_noise_ = config.sigma_gyro / root_dt;
  accel_noise_ = config.sigma_accel / root_dt;
  gyro_step_ = config.sigma_gyro_walk * root_dt;
  accel_step_ = config.sigma_accel_walk * root_dt;
}

void ImuSimulator::observe(Step& step) {
  do {
    measure(step);
  } while (next_ <= step.t * config_.per_tick);
}

void ImuSimulator::measure(Step& step) {
  // Dividing first makes the sample at a step fall on its stamp exactly.
  double stamp = static_cast<double>(next_) / static_cast<double>(config_.per_tick) *
                 trajectory_.tick();
  MotionState state = trajectory_.state(stamp);
  step.imu_gt = ImuTruth{state.velocity, gyro_bias_, accel_bias_};
  Vec3 gyro = perturb(add(state.angular_rate, gyro_bias_), gyro_noise_);
  Vec3 accel = perturb(add(specific_force(state, config_.gravity), accel_bias_), accel_noise_);
  step.imu.push_back(ImuSample{stamp, gyro, accel});
  gyro_bias_ = perturb(gyro_bias_, gyro_step_);
  accel_bias_ = perturb(accel_bias_, accel_step_);
  ++next_;
}

Vec3 ImuSimulator::perturb(const Vec3& v, double sigma) {
  double x = v[0] + rng_.gaussian(0.0, sigma);
  double y = v[1] + rng_.gaussian(0.0, sigma);
  return {x, y, v[2] + rng_.gaussian(0.0, sigma)};
}

}  // namespace slam::core
