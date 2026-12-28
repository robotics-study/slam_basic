#pragma once

#include <utility>
#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/strapdown.hpp"
#include "slam/core/types.hpp"

// Errors of an IMU and of the navigation solution integrated from it. The C++ mirror of
// python/slam/inertial/imu_model.py, operation for operation.
//
// The closed forms describe a body at rest whose errors are not corrected. They hold to first
// order in the tilt error, which turns gravity into a horizontal acceleration. The Allan
// variance separates white noise from the random walk of a bias in a recording taken at rest
// (El-Sheimy, Hou & Niu, IEEE Trans. Instrum. Meas. 57(1), 2008).

namespace slam::inertial {

// The state at the stamp of every sample, integrated from the first one.
std::vector<core::NavState> dead_reckon(const std::vector<core::ImuSample>& samples,
                                        const core::NavState& start, const core::ImuBias& bias,
                                        const core::Vec3& gravity);

// Position error along one horizontal axis after some time at rest. The first two are errors
// caused by a constant bias, the others standard deviations.
struct Drift {
  double accel_bias = 0.0;
  double gyro_bias = 0.0;
  double accel_noise = 0.0;
  double gyro_noise = 0.0;
  double accel_walk = 0.0;
  double gyro_walk = 0.0;
};

Drift drift(double t, double accel_bias, double gyro_bias, const core::ImuNoise& noise,
            double gravity);
// The exact horizontal error for a gyroscope bias about a horizontal axis. The tilt bias t
// turns the reaction to gravity by the same angle.
double gyro_bias_drift(double t, double bias, double gravity);

// One axis of a sensor at rest: white noise on a bias that starts at zero.
std::vector<double> record_at_rest(int count, double dt, double density, double walk,
                                   core::Rng& rng);
// Numbers of samples per cluster, evenly spaced on a logarithmic axis, up to a ninth of the
// recording: longer clusters are too few for a usable variance.
std::vector<int> cluster_sizes(int count, int per_decade);
// Square root of the overlapping Allan variance for clusters of m samples: half the mean
// squared difference of the averages of two successive clusters.
std::vector<double> allan_deviation(const std::vector<double>& readings, double dt,
                                    const std::vector<int>& sizes);
// Allan deviation of white noise plus a random walk.
double allan_model(double tau, double density, double walk);
// (density, walk) by linear least squares on the relative error of the variance. The number of
// independent clusters falls as 1 / tau, and so does the weight.
std::pair<double, double> fit_allan(const std::vector<double>& taus,
                                    const std::vector<double>& deviations);

}  // namespace slam::inertial
