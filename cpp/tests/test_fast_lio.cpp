// lidar_odometry/fast_lio — the C++ mirror of python/tests/test_fast_lio.py.

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/se3.hpp"
#include "slam/lidar_odometry/fast_lio.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using slam::lidar_odometry::FastLio;
using slam::lidar_odometry::Observation;
using slam::lidar_odometry::observe;

namespace {

ParamSet params() {
  return ParamSet::from_yaml(slam::test::repo_path("configs/lidar_odometry/fast_lio.yaml"));
}

slam::maps::Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

Episode first(const slam::maps::Scenario& from, std::size_t steps) {
  Episode episode = demo::episode_of(from);
  episode.steps.resize(steps);
  return episode;
}

// The larger one of the position errors after half of the steps and after all of them.
double position_error(const slam::maps::Scenario& from, std::size_t steps, const ParamSet& with) {
  const Episode episode = first(from, steps);
  double most = 0.0;
  for (std::size_t n : {steps / 2, steps}) {
    Episode part = episode;
    part.steps.resize(n);
    FastLio filter(with);
    filter.run(part, nullptr);
    const Vec3& p = filter.belief().state.nav.p;
    const Vec3& t = part.steps.back().gt3->t;
    most = std::max(most, std::hypot(p[0] - t[0], p[1] - t[1], p[2] - t[2]));
  }
  return most;
}

}  // namespace

TEST(FastLio, TheInformationOfOnePlane) {
  // A floor below a body that is turned by 90 degrees about z: the distance grows with the
  // height and with the rotation about the horizontal axes.
  Cloud floor;
  for (int i = -20; i <= 20; ++i) {
    for (int j = -20; j <= 20; ++j) floor.push_back({0.25 * i, 0.25 * j, 0.0});
  }
  const NavState nav{so3_exp({0.0, 0.0, std::acos(-1.0) / 2.0}), {0.0, 0.0, 1.0}, {}};
  const Observation got =
      observe(nav, {{2.0, 1.0, -0.9}, {0.0, 0.0, 5.0}}, KdTree(floor), {10, 1.0, 1e-6}, 0.1, 0.5);
  EXPECT_EQ(got.planes, 1);
  // The point is 0.1 m above the floor: z must fall. Seen from the body it is at (2, 1), so its
  // height is z + 1 dtheta_x - 2 dtheta_y.
  EXPECT_NEAR(got.b[5], -10.0, 1e-9);
  EXPECT_NEAR(got.b[0], -10.0, 1e-9);
  EXPECT_NEAR(got.b[1], 20.0, 1e-9);
  EXPECT_NEAR(got.b[2], 0.0, 1e-9);
  EXPECT_NEAR(got.lam[5][5], 100.0, 1e-9);
  EXPECT_NEAR(got.lam[1][1], 400.0, 1e-9);
  EXPECT_NEAR(got.lam[0][1], -200.0, 1e-9);
  EXPECT_NEAR(got.lam[3][3], 0.0, 1e-9);
}

TEST(FastLio, WhatTheEstimatorNeeds) {
  EXPECT_EQ(FastLio(params()).required_capabilities(),
            (std::set<Capability>{Capability::LIDAR, Capability::IMU}));
  ParamSet bad = params();
  EXPECT_THROW(bad.set("neighbors", 2), std::runtime_error);
  EXPECT_THROW(bad.set("motion", std::string("wheel")), std::runtime_error);
}

TEST(FastLio, TheFirstStepsOfTheHall) {
  // Pinned to the double, as in Python.
  const slam::maps::Scenario hall = scenario("hall01_lidar_loop");
  const Episode episode = first(hall, 41);
  ParamSet alone = params();
  alone.set("motion", std::string("constant_velocity"));
  const auto with_imu = evaluate(FastLio(params()).run(episode, nullptr), episode);
  EXPECT_EQ(with_imu.at("ate_rmse"), 0.0029598002668768672);
  EXPECT_EQ(with_imu.at("rpe_rmse"), 0.0017877899009515477);
  const auto without = evaluate(FastLio(alone).run(episode, nullptr), episode);
  EXPECT_EQ(without.at("ate_rmse"), 0.01958038861463882);
  EXPECT_EQ(without.at("rpe_rmse"), 0.005692160541583204);
}

TEST(FastLio, AFastTurnNeedsTheImu) {
  // Four times the published speed, until the end of the turn.
  slam::maps::Scenario hall = scenario("hall01_lidar_loop");
  hall.spline->knot /= 4.0;
  EXPECT_LT(position_error(hall, 36, params()), 0.03);
  for (const auto& [name, value] :
       {std::pair{"motion", "constant_velocity"}, std::pair{"compensation", "none"}}) {
    ParamSet changed = params();
    changed.set(name, std::string(value));
    EXPECT_GT(position_error(hall, 36, changed), 0.5) << name;
  }
}
