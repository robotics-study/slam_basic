// ekf_localization tests - the C++ mirror of python/tests/test_ekf_localization.py: the
// noise-free limit, growth of the uncertainty without landmarks and the same pinned runs.

#include <cmath>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/params.hpp"
#include "slam/core/sim.hpp"
#include "slam/filtering/ekf_localization.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

namespace {

using namespace slam::core;
using slam::filtering::EkfLocalization;
using slam::maps::Scenario;

Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

Episode episode_of(const Scenario& sc) {
  return build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor, &sc.landmarks,
                       sc.sigma_xy, sc.sigma_theta, sc.seed, sc.has_loops ? &sc.loops : nullptr);
}

ParamSet declared(const Episode& episode) {
  ParamSet params =
      ParamSet::from_yaml(slam::test::repo_path("configs/filtering/ekf_localization.yaml"));
  const Pose& start = episode.steps[0].gt;
  params.set("x0", start.x);
  params.set("y0", start.y);
  params.set("theta_deg", start.theta * (180.0 / kPi));
  return params;
}

TEST(EkfLocalization, RangeValidation) {
  ParamSet params =
      ParamSet::from_yaml(slam::test::repo_path("configs/filtering/ekf_localization.yaml"));
  EXPECT_THROW(params.set("sigma_xy", -0.1), std::runtime_error);
  EXPECT_THROW(params.set("sigma_bearing", 0.0), std::runtime_error);
}

TEST(EkfLocalization, NoiseFreeOdometryAndAKnownStartGiveTheTruePath) {
  Scenario sc = scenario("loop01_ring");
  sc.sigma_xy = sc.sigma_theta = 0.0;
  const Episode episode = episode_of(sc);
  ParamSet params = declared(episode);
  for (const char* key : {"start_sigma_xy", "start_sigma_theta", "sigma_xy", "sigma_theta"}) {
    params.set(key, 0.0);
  }
  EkfLocalization estimator(params);
  EXPECT_LT(evaluate(estimator.run(episode, nullptr), episode).at("ate_rmse"), 1e-12);
}

TEST(EkfLocalization, TheUncertaintyGrowsWhileNoLandmarkIsSeen) {
  Episode episode = episode_of(scenario("loop01_ring"));
  const ParamSet params = declared(episode);
  auto heading_variance_after = [&](size_t steps, bool blind) {
    Episode part = episode;
    part.steps.resize(steps);
    if (blind) part.steps.back().obs.clear();
    EkfLocalization estimator(params);
    estimator.run(part, nullptr);
    return estimator.estimate().covariance[2][2];
  };
  const double before = heading_variance_after(20, false);
  EXPECT_NEAR(heading_variance_after(21, true), before + 0.035 * 0.035, 1e-15);
  EXPECT_LT(heading_variance_after(21, false), heading_variance_after(21, true));
}

TEST(EkfLocalization, AScenarioWithoutALandmarkMapIsRejected) {
  Episode episode = episode_of(scenario("office01_landmarks"));
  const ParamSet params = declared(episode);
  episode.has_landmarks = false;
  EkfLocalization estimator(params);
  EXPECT_THROW(estimator.run(episode, nullptr), std::invalid_argument);
}

TEST(EkfLocalization, PinnedRuns) {
  const Episode office = episode_of(scenario("office01_landmarks"));
  EkfLocalization first(declared(office));
  auto metrics = evaluate(first.run(office, nullptr), office);
  EXPECT_EQ(metrics.at("ate_rmse"), 0.03917082872372606);
  EXPECT_EQ(metrics.at("rpe_rmse"), 0.04927079926942015);
  const Episode ring = episode_of(scenario("loop01_ring"));
  EkfLocalization second(declared(ring));
  metrics = evaluate(second.run(ring, nullptr), ring);
  EXPECT_EQ(metrics.at("ate_rmse"), 0.05089241905241553);
  EXPECT_EQ(metrics.at("rpe_rmse"), 0.061774694599491003);
}

}  // namespace
