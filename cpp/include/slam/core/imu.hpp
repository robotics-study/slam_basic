#pragma once

#include "slam/core/rng.hpp"
#include "slam/core/trajectory.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Gyroscope and accelerometer on a spline trajectory (spec/data_formats.md, "IMU 모델"). The
// exact readings come from the closed-form derivatives of the trajectory. The simulator adds
// the two error terms of the usual IMU model: white noise, given as a density so that the
// sampling rate does not change its integral, and a bias that performs a random walk.

// What an ideal accelerometer reads: R^T (a - g) with g = (0, 0, -gravity).
Vec3 specific_force(const MotionState& state, double gravity);

// `config` and `trajectory` must outlive the simulator. observe(step) must be called once per
// step in order, because every call advances the substream and the biases.
class ImuSimulator {
 public:
  ImuSimulator(const ImuConfig& config, const Spline& trajectory, long long seed);

  // Fill step.imu with the samples up to the stamp of step.t, and step.imu_gt.
  void observe(Step& step);

 private:
  void measure(Step& step);
  Vec3 perturb(const Vec3& v, double sigma);

  const ImuConfig& config_;
  const Spline& trajectory_;
  Rng rng_;
  Vec3 gyro_bias_;
  Vec3 accel_bias_;
  int next_ = 0;  // index of the next sample
  double gyro_noise_;
  double accel_noise_;
  double gyro_step_;
  double accel_step_;
};

}  // namespace slam::core
