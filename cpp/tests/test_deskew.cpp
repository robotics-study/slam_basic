// core/deskew and lidar_odometry/motion_distortion — the C++ mirror of
// python/tests/test_deskew.py.

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/alignment.hpp"
#include "slam/core/deskew.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/sim.hpp"
#include "slam/lidar_odometry/motion_distortion.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::lidar_odometry;

namespace {

constexpr double kPeriod = 0.1;
constexpr Vec3 kBias{0.01, -0.008, 0.005};

double apart(const Pose3& a, const Pose3& b) {
  const auto [rho, phi] = se3_log(compose(inverse(a), b));
  double most = 0.0;
  for (double v : rho) most = std::max(most, std::abs(v));
  for (double v : phi) most = std::max(most, std::abs(v));
  return most;
}

}  // namespace

TEST(Deskew, ConstantVelocityReachesBothEndsOfTheSweep) {
  const Pose3 step = se3_exp({0.3, 0.1, -0.05}, {0.1, -0.2, 0.4});
  const PoseAt pose_at = constant_velocity(step, kPeriod);
  EXPECT_EQ(apart(pose_at(0.0), {kIdentity, {}}), 0.0);
  EXPECT_LT(apart(pose_at(-kPeriod), inverse(step)), 1e-15);
  const std::vector<Vec3> points(3, {1.0, 1.0, 1.0});
  const std::vector<Vec3> got =
      deskew(points, {-0.1, -0.1, 0.0}, [](double d) { return Pose3{kIdentity, {d, 0.0, 0.0}}; });
  EXPECT_EQ(got, (std::vector<Vec3>{{0.9, 1, 1}, {0.9, 1, 1}, {1, 1, 1}}));
}

TEST(Deskew, GyroIsExactForConstantWorldVelocityAndConstantRate) {
  const Vec3 rate{0.4, -0.3, 2.0}, velocity{1.5, 0.2, -0.1};
  const auto pose = [&](double t) {
    return Pose3{so3_exp({rate[0] * t, rate[1] * t, rate[2] * t}),
                 {velocity[0] * t, velocity[1] * t, velocity[2] * t}};
  };
  std::vector<ImuSample> samples;
  for (int k = 0; k < 6; ++k) {
    samples.push_back({k == 5 ? 1.0 : 0.9 + 0.02 * k,
                       {rate[0] + kBias[0], rate[1] + kBias[1], rate[2] + kBias[2]},
                       {0.0, 0.0, 9.8}});
  }
  const PoseAt pose_at = integrated_gyro(
      samples, 1.0, kBias, compose(inverse(pose(0.8)), pose(0.9)), kPeriod);
  for (double offset : {0.0, -0.013, -0.04, -0.077, -kPeriod}) {
    EXPECT_LT(apart(pose_at(offset), compose(inverse(pose(1.0)), pose(1.0 + offset))), 1e-14);
  }
}

TEST(Deskew, BackwardPropagationReturnsThroughTheForwardStates) {
  // The midpoint step is undone exactly by the same step with -dt.
  const ImuBias bias{kBias, {0.08, -0.05, 0.1}};
  const Vec3 gravity{0.1, -0.2, -9.8};
  std::vector<ImuSample> samples;
  for (int k = 0; k < 6; ++k) {
    samples.push_back({0.02 * k, {1.0 + k, -2.0 + 0.5 * k, 3.0 - k}, {k - 2.0, 1.0, 9.0 + k}});
  }
  std::vector<NavState> states{{so3_exp({0.3, -0.2, 1.0}), {4.0, 5.0, 1.0}, {1.2, -0.3, 0.1}}};
  for (int k = 1; k < 6; ++k) {
    states.push_back(advance(states.back(), unbiased_mean(samples[k - 1], samples[k], bias),
                             gravity, samples[k].stamp - samples[k - 1].stamp));
  }
  const PoseAt pose_at = backward_propagation(samples, states.back(), bias, gravity);
  const Pose3 back = inverse({states.back().r, states.back().p});
  for (int k = 0; k < 6; ++k) {
    EXPECT_LT(apart(pose_at(samples[k].stamp - samples.back().stamp),
                    compose(back, {states[k].r, states[k].p})),
              1e-14);
  }
}

TEST(Deskew, TheFirstMotionKeepsTheStartVelocityAndRate) {
  const Pose3 got = first_motion({{so3_exp({0.0, 0.0, M_PI / 2}), {5, 5, 0}}, {0, 2, 0}}, kPeriod);
  EXPECT_NEAR(got.t[0], 0.2, 1e-15);
  EXPECT_NEAR(got.t[1], 0.0, 1e-15);
  const Pose3 turning = first_motion({Pose3{}, {}, {0.0, 0.0, 2.0}}, kPeriod);
  EXPECT_LT(apart(turning, {so3_exp({0.0, 0.0, 2.0 * kPeriod}), {}}), 1e-15);
}

TEST(MotionDistortion, FactorsOfTheFirstOrderErrors) {
  EXPECT_EQ(coefficients(Correction::kNone, -kPeriod, kPeriod),
            (std::pair{kPeriod, -0.5 * kPeriod * kPeriod}));
  EXPECT_DOUBLE_EQ(coefficients(Correction::kPrevious, -kPeriod, kPeriod).second,
                   kPeriod * kPeriod);
  EXPECT_DOUBLE_EQ(coefficients(Correction::kCurrent, -kPeriod / 2, kPeriod).second,
                   kPeriod * kPeriod / 8);
  EXPECT_EQ(applied({1, 2, 3, 0, 0, 1}, {5, 0, 0}), (Vec3{1, 7, 3}));
  EXPECT_FALSE(parse_correction("imu").has_value());
}

TEST(MotionDistortion, TheErrorsOfTheFastTurn) {
  // The sweep with the largest distortion, pinned to the double as in Python.
  const slam::maps::Scenario sc = slam::maps::load_scenario(
      slam::test::repo_path("maps/scenarios/hall01_lidar_loop.yaml"));
  const Episode episode = demo::episode_of(sc);
  const Spline spline(*sc.spline);
  const Lidar lidar(*sc.lidar, spline.tick());
  const Step &step = episode.steps[118], &before = episode.steps[117];
  std::vector<Vec3> points;
  std::vector<double> offset;
  for (const LidarPoint& p : lidar.decode(*step.cloud)) {
    points.push_back(act(lidar.mount(), p.point));
    offset.push_back(p.offset);
  }
  std::vector<ImuSample> samples{before.imu.back()};
  samples.insert(samples.end(), step.imu.begin(), step.imu.end());
  const PoseAt truth = true_pose(spline, 11.8);
  const std::array<std::pair<const char*, double>, 4> expected{{{"none", 1.0304369024935796},
                                                                {"previous", 0.018058158068208027},
                                                                {"current", 0.002191607962500779},
                                                                {"gyro", 0.0033796194065147723}}};
  for (const auto& [name, rms] : expected) {
    const PoseAt pose_at =
        correction(*parse_correction(name), spline, 11.8, kPeriod, samples, kBias);
    EXPECT_EQ(corrected(points, offset, pose_at, truth).rms, rms) << name;
  }
  // The first-order formula of the correction by the previous motion at the start of the sweep.
  // The body turns by 0.35 rad during it, so terms of second order are not small here.
  const Vec6 rate = velocity_rate(spline, 11.8, kPeriod);
  const Vec3 p{4.0, 3.0, 0.0};
  const Pose3 at =
      correction(Correction::kPrevious, spline, 11.8, kPeriod, samples, kBias)(-kPeriod);
  const Vec3 got = act(at, p), want = act(truth(-kPeriod), p), first = applied(rate, p);
  for (int k = 0; k < 3; ++k) {
    EXPECT_NEAR(got[k] - want[k], kPeriod * kPeriod * first[k], 0.02) << k;
  }
}
