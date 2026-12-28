// The spline trajectory and the IMU on it — the C++ mirror of python/tests/test_trajectory.py
// and test_imu.py.

#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/estimator.hpp"
#include "slam/core/imu.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/trajectory.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;

namespace {

const std::vector<Vec6> kControl{
    {0.0, 0.0, 0.3, 0.0, 0.0, 0.0},      {1.0, 0.2, 0.5, 20.0, -30.0, 80.0},
    {1.5, 1.4, 0.2, -40.0, 85.0, 200.0}, {0.4, 2.0, 0.4, 10.0, 95.0, 330.0},
    {-0.5, 1.0, 0.6, 30.0, 20.0, 400.0}, {0.0, 0.0, 0.3, 0.0, 0.0, 520.0}};

void expect_near(const Vec3& a, const Vec3& b, double tol) {
  for (size_t k = 0; k < 3; ++k) EXPECT_NEAR(a[k], b[k], tol) << "axis " << k;
}

Vec3 slope(const Vec3& a, const Vec3& b, double dt) {
  return {(b[0] - a[0]) / dt, (b[1] - a[1]) / dt, (b[2] - a[2]) / dt};
}

slam::maps::Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

std::vector<ImuSample> samples(const Spline& spline, const ImuConfig& config) {
  ImuSimulator simulator(config, spline, 1);
  std::vector<ImuSample> out;
  for (int t = 0; t < spline.steps(); ++t) {
    Step step;
    step.t = t;
    simulator.observe(step);
    out.insert(out.end(), step.imu.begin(), step.imu.end());
  }
  return out;
}

double norm(const Vec3& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// Position error after integrating ideal samples from the true start state with the mean of
// both ends of each interval.
double integration_error(const Spline& spline, int per_tick) {
  ImuConfig ideal;
  ideal.per_tick = per_tick;
  std::vector<ImuSample> s = samples(spline, ideal);
  MotionState start = spline.state(0.0);
  Rotation r = start.pose.r;
  Vec3 v = start.velocity, p = start.pose.t;
  for (size_t k = 0; k + 1 < s.size(); ++k) {
    double dt = s[k + 1].stamp - s[k].stamp;
    Vec3 turn;
    for (size_t j = 0; j < 3; ++j) turn[j] = (s[k].gyro[j] + s[k + 1].gyro[j]) / 2 * dt;
    Rotation next = multiply(r, so3_exp(turn));
    Vec3 before = rotate(r, s[k].accel), after = rotate(next, s[k + 1].accel);
    for (size_t j = 0; j < 3; ++j) {
      double a = (before[j] + after[j]) / 2 - (j == 2 ? ideal.gravity : 0.0);
      p[j] += v[j] * dt + a * dt * dt / 2;
      v[j] += a * dt;
    }
    r = next;
  }
  return norm(slope(spline.pose(s.back().stamp).t, p, 1.0));
}

}  // namespace

TEST(Spline, DerivativesMatchFiniteDifferences) {
  Spline spline(SplineConfig{0.1, 0.4, kControl});
  const double h = 1e-5;
  for (double time : {0.05, 0.31, 0.4, 0.77, 1.1}) {
    MotionState before = spline.state(time - h), now = spline.state(time);
    MotionState after = spline.state(time + h);
    expect_near(now.velocity, slope(before.pose.t, after.pose.t, 2 * h), 1e-7);
    expect_near(now.acceleration, slope(before.velocity, after.velocity, 2 * h), 1e-3);
    Vec3 turn = so3_log(multiply(transpose(before.pose.r), after.pose.r));
    expect_near(now.angular_rate, slope({}, turn, 2 * h), 1e-6);
  }
}

TEST(Spline, StepsAndRest) {
  Spline spline(SplineConfig{0.1, 0.4, kControl});
  EXPECT_NEAR(spline.duration(), 1.2, 1e-12);
  EXPECT_EQ(spline.steps(), 13);  // 1.2 / 0.1 falls just below 12 in floating point
  EXPECT_LT(std::abs(spline.planar_pose(1.0).theta), kPi);
  Vec6 point{1.1, -2.3, 0.7, 3.0, -5.0, 77.0};
  Spline still(SplineConfig{0.1, 0.3, std::vector<Vec6>(5, point)});
  MotionState state = still.state(0.45);
  EXPECT_EQ(state.pose.t, (Vec3{1.1, -2.3, 0.7}));
  EXPECT_EQ(state.pose.r, from_degrees(point).r);
  EXPECT_EQ(norm(state.velocity) + norm(state.acceleration) + norm(state.angular_rate), 0.0);
}

TEST(Imu, IntegratingIdealSamplesConvergesWithSecondOrder) {
  SplineConfig config = *scenario("room03_imu_walk").spline;
  config.control.resize(23);  // 10 s
  Spline spline(config);
  double coarse = integration_error(spline, 10), fine = integration_error(spline, 20);
  EXPECT_NEAR(std::log2(coarse / fine), 2.0, 0.1);
  EXPECT_LT(fine, 1e-3);
}

TEST(Imu, AtRestReadsTheReactionToGravity) {
  Spline still(SplineConfig{0.1, 0.1, std::vector<Vec6>(4, {0.0, 0.0, 0.0, 30.0, 0.0, 70.0})});
  ImuSample first = samples(still, ImuConfig{}).front();
  EXPECT_EQ(first.gyro, (Vec3{}));
  expect_near(first.accel, {0.0, 9.81 / 2, 9.81 * std::sqrt(3.0) / 2}, 1e-14);
}

TEST(Imu, NoiseHasTheDeclaredDensities) {
  Spline still(SplineConfig{1.0, 1000.0, std::vector<Vec6>(5)});
  ImuConfig config{10, 0.2, 0.5, 0.03, 0.07, {}, {}, 0.0};
  ImuSimulator simulator(config, still, 7);
  double white = 0.0, walk = 0.0;
  Vec3 last{};
  const int ticks = 2000;
  for (int t = 0; t <= ticks; ++t) {
    Step step;
    step.t = t;
    simulator.observe(step);
    for (size_t k = 0; k < 3; ++k) {
      double error = step.imu.back().gyro[k] - step.imu_gt->gyro_bias[k];
      double moved = step.imu_gt->accel_bias[k] - last[k];
      white += error * error / (3.0 * ticks);
      walk += moved * moved / (3.0 * ticks);
    }
    last = step.imu_gt->accel_bias;
  }
  EXPECT_NEAR(std::sqrt(white), 0.2 / std::sqrt(0.1), 0.02);
  EXPECT_NEAR(std::sqrt(walk), 0.07, 0.002);
}

TEST(Imu, SensorsRunAtTheirOwnRates) {
  slam::maps::Scenario sc = scenario("room03_camera_imu");
  Episode ep = build_episode(sc.grid, {}, INFINITY, sc.sensor, &sc.landmarks, 0.0, 0.0, 1,
                             nullptr, &sc.camera, &sc.points, nullptr, &*sc.spline, &*sc.imu);
  ASSERT_EQ(ep.steps.size(), 201u);
  for (const Step& step : ep.steps) {
    EXPECT_EQ(step.has_obs, step.t % 10 == 0);
    EXPECT_EQ(step.has_features, step.t % 2 == 0);
    EXPECT_EQ(step.imu.size(), step.t == 0 ? 1u : 20u);
    EXPECT_EQ(step.imu.back().stamp, *step.stamp);  // exactly
  }
  EXPECT_EQ(ep.body_camera->t, (Vec3{0.15, 0.0, 0.1}));
  EXPECT_EQ(ep.start->pose.t, ep.steps.front().gt3->t);
}

TEST(Imu, IsAnExtraInputThatNeedsASpline) {
  slam::maps::Scenario sc = scenario("room03_imu_walk");
  std::set<Capability> provided = provided_capabilities(sc.sensor, nullptr, nullptr, &*sc.imu);
  EXPECT_NO_THROW(check_capabilities("eskf", {Capability::IMU}, provided));
  EXPECT_EQ(capability_from(to_string(Capability::IMU)), Capability::IMU);
  provided.erase(Capability::IMU);
  EXPECT_THROW(check_capabilities("eskf", {Capability::IMU}, provided), std::runtime_error);
  EXPECT_THROW(build_episode(sc.grid, {{1.0, 1.0}, {2.0, 1.0}}, 0.5, sc.sensor, &sc.landmarks, 0.0,
                             0.0, 1, nullptr, nullptr, nullptr, nullptr, nullptr, &*sc.imu),
               std::runtime_error);
}
