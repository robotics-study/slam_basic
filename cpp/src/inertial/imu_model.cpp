#include "slam/inertial/imu_model.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/libm.hpp"

namespace slam::inertial {

using core::ImuBias;
using core::ImuNoise;
using core::ImuSample;
using core::NavState;
using core::Vec3;

std::vector<NavState> dead_reckon(const std::vector<ImuSample>& samples, const NavState& start,
                                  const ImuBias& bias, const Vec3& gravity) {
  std::vector<NavState> states{start};
  for (size_t k = 0; k + 1 < samples.size(); ++k) {
    const core::Motion motion = core::unbiased_mean(samples[k], samples[k + 1], bias);
    states.push_back(core::advance(states.back(), motion, gravity,
                                   samples[k + 1].stamp - samples[k].stamp));
  }
  return states;
}

Drift drift(double t, double accel_bias, double gyro_bias, const ImuNoise& noise, double gravity) {
  const double t2 = t * t;
  const double root = std::sqrt(t);
  return {0.5 * accel_bias * t2,
          gravity * gyro_bias * t2 * t / 6.0,
          noise.accel * t * root / std::sqrt(3.0),
          gravity * noise.gyro * t2 * root / std::sqrt(20.0),
          noise.accel_walk * t2 * root / std::sqrt(20.0),
          gravity * noise.gyro_walk * t2 * t * root / std::sqrt(252.0)};
}

double gyro_bias_drift(double t, double bias, double gravity) {
  return gravity * (bias * t - core::libm_sin(bias * t)) / (bias * bias);
}

std::vector<double> record_at_rest(int count, double dt, double density, double walk,
                                   core::Rng& rng) {
  const double sigma = density / std::sqrt(dt), step = walk * std::sqrt(dt);
  double bias = 0.0;
  std::vector<double> out;
  for (int k = 0; k < count; ++k) {
    out.push_back(bias + rng.gaussian(0.0, sigma));
    bias += rng.gaussian(0.0, step);
  }
  return out;
}

std::vector<int> cluster_sizes(int count, int per_decade) {
  std::vector<int> out;
  for (int k = 0;; ++k) {
    const double exact = std::pow(10.0, static_cast<double>(k) / static_cast<double>(per_decade));
    const int size = static_cast<int>(std::floor(exact + 0.5));
    if (9 * size > count) return out;
    if (out.empty() || size > out.back()) out.push_back(size);
  }
}

std::vector<double> allan_deviation(const std::vector<double>& readings, double dt,
                                    const std::vector<int>& sizes) {
  std::vector<double> total{0.0};
  for (double x : readings) total.push_back(total.back() + x * dt);
  std::vector<double> out;
  for (int size : sizes) {
    const size_t m = static_cast<size_t>(size);
    const size_t terms = total.size() - 2 * m;
    double s = 0.0;
    for (size_t k = 0; k < terms; ++k) {
      const double d = total[k + 2 * m] - 2.0 * total[k + m] + total[k];
      s += d * d;
    }
    const double tau = static_cast<double>(m) * dt;
    out.push_back(std::sqrt(s / (2.0 * tau * tau * static_cast<double>(terms))));
  }
  return out;
}

double allan_model(double tau, double density, double walk) {
  return std::sqrt(density * density / tau + walk * walk * tau / 3.0);
}

std::pair<double, double> fit_allan(const std::vector<double>& taus,
                                    const std::vector<double>& deviations) {
  double aa = 0.0, ab = 0.0, bb = 0.0, ay = 0.0, by = 0.0;
  for (size_t k = 0; k < taus.size(); ++k) {
    const double tau = taus[k];
    const double variance = deviations[k] * deviations[k];
    const double a = 1.0 / (tau * variance), b = tau / (3.0 * variance);
    const double w = 1.0 / tau;
    aa += w * a * a;
    ab += w * a * b;
    bb += w * b * b;
    ay += w * a;
    by += w * b;
  }
  const double det = aa * bb - ab * ab;
  const double white = (bb * ay - ab * by) / det;
  const double walk = (aa * by - ab * ay) / det;
  // Noise in the estimate can push a small coefficient below zero.
  return {std::sqrt(std::max(white, 0.0)), std::sqrt(std::max(walk, 0.0))};
}

}  // namespace slam::inertial
