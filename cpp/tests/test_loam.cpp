// loam — the C++ mirror of python/tests/test_loam.py. The pinned doubles are the same.

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/deskew.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"
#include "slam/lidar_odometry/loam.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::lidar_odometry;

namespace {

const Pose3 kStill{kIdentity, {}};
const Pose3 kTrue = se3_exp({0.05, -0.04, 0.03}, {0.01, -0.02, 0.03});
const Solver kSolver{{0.1, 0.1}, 50.0, 0.0, 1e-10, 40};

double apart(const Pose3& a, const Pose3& b) {
  const auto [rho, phi] = se3_log(compose(inverse(a), b));
  double most = 0.0;
  for (double v : rho) most = std::max(most, std::abs(v));
  for (double v : phi) most = std::max(most, std::abs(v));
  return most;
}

ParamSet params() {
  return ParamSet::from_yaml(slam::test::repo_path("configs/lidar_odometry/loam.yaml"));
}

Episode first_steps(std::size_t steps) {
  Episode episode = demo::episode_of(slam::maps::load_scenario(
      slam::test::repo_path("maps/scenarios/hall01_lidar_loop.yaml")));
  episode.steps.resize(steps);
  return episode;
}

std::map<std::string, double> metrics_of(ParamSet p, const Episode& episode) {
  return evaluate(Loam(std::move(p)).run(episode, nullptr), episode);
}

// Features on three vertical lines and three planes, with their true lines and planes.
struct Corners {
  Clouds clouds;
  std::array<std::vector<Pair>, 2> pairs;

  Corners() {
    Rng rng(5);
    constexpr double at[3][2] = {{3, 3}, {-3, 3}, {-3, -3}};
    for (int i = 0; i < 30; ++i) {
      const double x = at[i % 3][0], y = at[i % 3][1];
      clouds[0].push_back({x, y, 2.0 * rng.uniform01() - 1.0});
      pairs[0].push_back({i, {x, y, 0.0}, {1, 0, 0, 1, 0, 0}});
    }
    for (int i = 0; i < 60; ++i) {
      Vec3 p, n{};
      for (double& v : p) v = 6.0 * rng.uniform01() - 3.0;
      p[i % 3] = -1.5;
      n[i % 3] = 1.0;
      clouds[1].push_back(p);
      pairs[1].push_back({i, {-1.5, -1.5, -1.5}, outer(n)});
    }
  }

  FindPairs find() const {
    return [this](const Cloud& y, bool line) {
      return y.empty() ? std::vector<Pair>{} : pairs[line ? 0 : 1];
    };
  }
};

}  // namespace

TEST(Loam, GroundIsFlatAndBelowTheSensor) {
  // Column 0: two floor returns and a wall return. Column 1: a wall only. Column 2: a ceiling.
  const Cloud points{{2, 0, -1}, {3, 0, -1}, {3.5, 0, 0.2}, {0, 3, -1}, {0, 3, -0.5},
                     {-2, 0, 2}, {-3, 0, 2}};
  EXPECT_EQ(ground_returns(points, {0, 1, 2, 0, 1, 1, 2}, {0, 0, 0, 1, 1, 2, 2}, 3),
            (std::vector<bool>{true, true, false, false, false, false, false}));
}

TEST(Loam, LinesAndPlanesThroughTargets) {
  const KdTree edges({{1, 0, 0}, {1, 0, 1}, {1, 0, 9}, {5, 5, 0}});
  const std::vector<Pair> line =
      line_pairs({{1.3, 0.4, 0.2}, {5, 5, 0.1}, {9, 9, 9}}, {0, 1, 9, 5}, edges, 1.0);
  ASSERT_EQ(line.size(), 1U);
  EXPECT_EQ(line[0].projector, (Symmetric{1, 0, 0, 1, 0, 0}));
  const KdTree planes({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {2, 0, 0}, {8, 8, 0}});
  const std::vector<Pair> plane =
      plane_pairs({{0.1, 0.1, 0.5}, {8, 8, 0.1}}, {0, 0, 1, 0, 6}, planes, 1.0);
  ASSERT_EQ(plane.size(), 1U);
  EXPECT_EQ(plane[0].projector, (Symmetric{0, 0, 0, 0, 0, 1}));
}

TEST(Loam, TheAlignmentRecoversThePose) {
  const Corners corners;
  const Clouds own{moved(inverse(kTrue), corners.clouds[0]),
                   moved(inverse(kTrue), corners.clouds[1])};
  const Place place = [&](const Pose3& t) { return Clouds{moved(t, own[0]), moved(t, own[1])}; };
  const Solution got = align(kStill, place, corners.find(),
                             {std::vector<double>(30, 1.0), std::vector<double>(60, 1.0)}, kSolver);
  EXPECT_LT(apart(got.pose, kTrue), 1e-8);
  EXPECT_EQ(got.rank, 6);
  const FindPairs none = [](const Cloud&, bool) { return std::vector<Pair>{}; };
  EXPECT_TRUE(align(kStill, place, none, {}, kSolver).poses.empty());
}

TEST(Loam, TheJointSolutionUsesTheShareOfTheSweep) {
  const Corners corners;
  Clouds raw;
  std::array<std::vector<double>, 2> offsets, share;
  const PoseAt true_at = constant_velocity(kTrue, 0.1);
  for (std::size_t kind = 0; kind < 2; ++kind) {
    const Cloud& cloud = corners.clouds[kind];
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const double s = 0.1 + 0.9 * static_cast<double>(i) / static_cast<double>(cloud.size() - 1);
      share[kind].push_back(s);
      offsets[kind].push_back(0.1 * (s - 1.0));
      raw[kind].push_back(
          act(inverse(compose(kTrue, true_at(offsets[kind].back()))), cloud[i]));
    }
  }
  const Place place = [&](const Pose3& motion) {
    const PoseAt at = constant_velocity(motion, 0.1);
    return Clouds{moved(motion, deskew(raw[0], offsets[0], at)),
                  moved(motion, deskew(raw[1], offsets[1], at))};
  };
  EXPECT_LT(apart(align(kStill, place, corners.find(), share, kSolver).pose, kTrue), 1e-8);
}

// H is divided by the weights that entered it, so the threshold means the same in the joint
// solution.
TEST(Loam, TheShareDoesNotChangeTheThreshold) {
  const Corners corners;
  const Place place = [&](const Pose3& t) {
    return Clouds{moved(t, corners.clouds[0]), moved(t, corners.clouds[1])};
  };
  Solver once = kSolver;
  once.max_iterations = 1;
  const auto information = [&](double s) {
    return align(kStill, place, corners.find(),
                 {std::vector<double>(30, s), std::vector<double>(60, s)}, once)
        .information;
  };
  const auto whole = information(1.0), half = information(0.5);
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) EXPECT_NEAR(half[r][c], whole[r][c], 1e-13);
  }
}

TEST(Loam, PublishedDefaultsRangesAndNeeds) {
  ParamSet p = params();
  EXPECT_EQ(p.section(), "lidar_odometry");
  EXPECT_EQ(p.get_string("variant"), "loam");
  EXPECT_THROW(p.set("window", 0), std::runtime_error);
  EXPECT_THROW(p.set("variant", std::string("lio_sam")), std::runtime_error);
  const Loam loam(params());
  EXPECT_THROW(check_capabilities(loam.name(), loam.required_capabilities(), {Capability::IMU}),
               std::runtime_error);
}

TEST(Loam, TheFirstStepsOfTheHall) {
  const Episode episode = first_steps(41);
  const auto loam = metrics_of(params(), episode);
  EXPECT_EQ(loam.at("ate_rmse"), 0.033967632051640446);
  EXPECT_EQ(loam.at("rpe_rmse"), 0.010767892123136006);
  ParamSet lego = params();
  lego.set("variant", std::string("lego_loam"));
  const auto ground = metrics_of(lego, episode);
  EXPECT_EQ(ground.at("ate_rmse"), 0.079744531220710152);
  EXPECT_EQ(ground.at("rpe_rmse"), 0.039881222196392715);
}

TEST(Loam, MappingCorrectsTheOdometry) {
  const Episode episode = first_steps(81);
  ParamSet often = params(), never = params();
  often.set("map_every", 5);
  never.set("map_every", 1000);
  EXPECT_LT(metrics_of(often, episode).at("ate_rmse"),
            0.6 * metrics_of(never, episode).at("ate_rmse"));
}
