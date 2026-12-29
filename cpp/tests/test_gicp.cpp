// gicp — the C++ mirror of python/tests/test_gicp.py. The pinned doubles are the same.

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"
#include "slam/maps/loader.hpp"
#include "slam/registration/gicp.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::registration;

namespace {

const Pose3 kStill{kIdentity, {}};
const Pose3 kTrue = se3_exp({0.12, -0.08, 0.05}, {0.02, -0.03, 0.05});

// Points on the planes y = -2, z = -1 and, with `three`, x = 3. They stay away from the lines
// where the planes meet.
std::vector<Vec3> planes(long long seed, bool three = true) {
  Rng rng(seed);
  std::vector<Vec3> out;
  for (std::size_t axis = three ? 0 : 1; axis < 3; ++axis) {
    for (int i = 0; i < 500; ++i) {
      Vec3 p;
      for (double& v : p) v = -0.3 + 2.6 * rng.uniform01();
      p[axis] = axis == 0 ? 3.0 : axis == 1 ? -2.0 : -1.0;
      out.push_back(p);
    }
  }
  return out;
}

double error(const Pose3& got) {
  const auto [rho, phi] = se3_log(compose(inverse(kTrue), got));
  double most = 0.0;
  for (double v : rho) most = std::max(most, std::abs(v));
  for (double v : phi) most = std::max(most, std::abs(v));
  return most;
}

Alignment run(ResidualKind residual, const std::vector<Vec3>& target,
              const std::vector<Vec3>& source, GicpSettings settings = {}) {
  settings.residual = residual;
  return align(source, Surface(source, 20).normals, Surface(target, 20), kStill, settings);
}

ParamSet params() {
  return ParamSet::from_yaml(slam::test::repo_path("configs/registration/gicp.yaml"));
}

Episode first_steps(const std::string& name, std::size_t steps) {
  const slam::maps::Scenario sc =
      slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
  Episode episode = demo::episode_of(sc);
  episode.steps.resize(steps);
  return episode;
}

std::map<std::string, double> metrics_of(ParamSet p, const Episode& episode) {
  return evaluate(Gicp(std::move(p)).run(episode, nullptr), episode);
}

}  // namespace

TEST(Gicp, PlanesSampledElsewhere) {
  const std::vector<Vec3> target = planes(1), source = moved(inverse(kTrue), planes(2));
  GicpSettings settings;
  settings.d_max = 0.5;
  settings.max_iterations = 60;
  EXPECT_GT(error(run(ResidualKind::PointToPoint, target, source, settings).pose), 0.002);
  EXPECT_LT(error(run(ResidualKind::Gicp, target, source, settings).pose), 1e-4);
  EXPECT_LT(error(run(ResidualKind::PointToPlane, target, source, settings).pose), 1e-12);
}

TEST(Gicp, TheInformationMatrixOfNormalsThatDifferByAnAngle) {
  // Eigenvalues of C_A + C_B: 2 along the line where the planes meet, and
  // 2 - (1 - s^2) (1 +- cos t) along the sum and the difference of the normals.
  const double sigma = 0.1, t = 0.8, flat = 1.0 - sigma * sigma;
  const Vec3 na{std::cos(t / 2), std::sin(t / 2), 0.0}, nb{std::cos(t / 2), -std::sin(t / 2), 0.0};
  const Symmetric m = pair_information(ResidualKind::Gicp, sigma, kStill, na, nb);
  EXPECT_NEAR(m[0], 1.0 / (2.0 - flat * (1.0 + std::cos(t))), 1e-12);
  EXPECT_NEAR(m[3], 1.0 / (2.0 - flat * (1.0 - std::cos(t))), 1e-12);
  EXPECT_NEAR(m[5], 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(pair_information(ResidualKind::PointToPoint, 0.5, kStill, na, nb)[0], 4.0);
  EXPECT_DOUBLE_EQ(pair_information(ResidualKind::PointToPlane, 0.5, kStill, na, {0, 0, 1})[5],
                   4.0);
}

TEST(Gicp, TheNormalMatrixOfACorridor) {
  // Sixteen points on the walls, the floor and the ceiling of a corridor along x, and four more
  // on an end wall. Only the end wall gives information along x.
  std::vector<Vec3> points, normals;
  for (double x : {-4.0, 4.0})
    for (double y : {-1.25, 1.25})
      for (double z : {-1.0, 1.0}) points.push_back({x, y, z}), normals.push_back({0, 1, 0});
  for (double x : {-4.0, 4.0})
    for (double y : {-0.5, 0.5})
      for (double z : {-1.35, 1.35}) points.push_back({x, y, z}), normals.push_back({0, 0, 1});
  GicpSettings settings;
  settings.residual = ResidualKind::PointToPlane;
  settings.sigma = 1.0;
  settings.max_iterations = 1;
  const auto check = [&](const std::array<double, 6>& want) {
    Surface surface(points, 3);
    surface.normals = normals;
    const Matrix h = align(points, normals, surface, kStill, settings).history.at(0).information;
    for (std::size_t i = 0; i < 6; ++i)
      for (std::size_t j = 0; j < 6; ++j) EXPECT_NEAR(h[i][j], i == j ? want[i] : 0.0, 1e-9);
  };
  check({0, 8, 8, 10, 128, 128});
  for (double y : {-0.5, 0.5})
    for (double z : {-0.5, 0.5}) points.push_back({12, y, z}), normals.push_back({1, 0, 0});
  check({4, 8, 8, 10, 129, 129});
}

TEST(Gicp, TwoPlanesLeaveOneDirectionOpen) {
  const std::vector<Vec3> target = planes(1, false);
  const std::vector<Vec3> source = moved(inverse(kTrue), planes(2, false));
  GicpSettings settings;
  settings.residual = ResidualKind::PointToPlane;
  settings.min_information = 0.002;
  const Alignment got = align(source, Surface(source, 20).normals, Surface(target, 20),
                              {kIdentity, {0.2, 0.0, 0.0}}, settings);
  for (const GicpIteration& it : got.history) EXPECT_EQ(it.rank, 5);
  EXPECT_NEAR(got.pose.t[0], 0.2, 0.02);
  EXPECT_NEAR(got.pose.t[1], kTrue.t[1], 1e-3);
  EXPECT_NEAR(got.pose.t[2], kTrue.t[2], 1e-3);
}

TEST(Gicp, TheCauchyLossBoundsWrongPairs) {
  std::vector<Vec3> clean = planes(2);
  for (std::size_t i = 0; i < 150; ++i) clean[i][0] -= 0.4;
  const std::vector<Vec3> target = planes(1), source = moved(inverse(kTrue), clean);
  GicpSettings robust;
  robust.threshold = 1.0;
  EXPECT_LT(error(run(ResidualKind::PointToPlane, target, source, robust).pose),
            0.1 * error(run(ResidualKind::PointToPlane, target, source).pose));
}

TEST(Gicp, TooFewPairsLeaveThePose) {
  const Alignment got = run(ResidualKind::Gicp, planes(1), {{100.0, 0.0, 0.0}});
  EXPECT_EQ(got.pose.t, kStill.t);
  EXPECT_TRUE(got.history.empty());
}

TEST(Gicp, PublishedDefaultsRangesAndNeeds) {
  ParamSet p = params();
  EXPECT_EQ(p.section(), "registration");
  EXPECT_EQ(p.get_string("residual"), "gicp");
  EXPECT_THROW(p.set("sigma", 0.0), std::runtime_error);
  EXPECT_THROW(p.set("residual", std::string("ndt")), std::runtime_error);
  const Gicp gicp(params());
  EXPECT_THROW(check_capabilities(gicp.name(), gicp.required_capabilities(), {Capability::IMU}),
               std::runtime_error);
}

TEST(Gicp, TheFirstStepsOfTheHall) {
  const Episode episode = first_steps("hall01_lidar_loop", 31);
  const auto got = metrics_of(params(), episode);
  EXPECT_EQ(got.at("ate_rmse"), 0.036817967389532712);
  EXPECT_EQ(got.at("rpe_rmse"), 0.0045670805301127378);
}

TEST(Gicp, TheCorridorKeepsTheMotionAlongItsAxis) {
  const Episode episode = first_steps("corridor04_lidar_degenerate", 61);
  ParamSet solved = params();
  solved.set("min_information", 0.0);
  EXPECT_LT(metrics_of(params(), episode).at("ate_rmse"),
            0.5 * metrics_of(solved, episode).at("ate_rmse"));
}
