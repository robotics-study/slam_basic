// visual_slam and the graph of core/similarity — the C++ mirror of
// python/tests/test_visual_slam.py and test_similarity.py. The runs of Python are pinned bit
// for bit, since the operation order is the contract.

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/similarity.hpp"
#include "slam/visual_slam/orb_slam.hpp"
#include "slam/visual_slam/visual_odometry.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::visual_slam;

namespace {

using Values = std::vector<std::pair<std::string, ParamValue>>;

slam::maps::Scenario scenario() {
  return slam::maps::load_scenario(
      slam::test::repo_path("maps/scenarios/room03_camera_loop.yaml"));
}

slam::maps::Scenario exact_scenario() {
  slam::maps::Scenario sc = scenario();
  sc.camera.sigma_pixel = 0.0;
  sc.camera.p_detect = 1.0;
  sc.camera.p_outlier = 0.0;
  sc.camera.false_rate = 0.0;
  sc.camera.descriptor_flip = 0.0;
  return sc;
}

ParamSet params_of(const std::string& name, const Episode& episode, const Values& values) {
  ParamSet params =
      ParamSet::from_yaml(slam::test::repo_path("configs/visual_slam/" + name + ".yaml"));
  const Pose& start = episode.steps[0].gt;
  params.set("x0", start.x);
  params.set("y0", start.y);
  params.set("theta_deg", start.theta * (180.0 / kPi));
  for (const auto& [key, value] : values) params.set(key, value);
  return params;
}

std::vector<Pose> truth_of(const Episode& episode) {
  std::vector<Pose> out;
  for (const Step& step : episode.steps) out.push_back(step.gt);
  return out;
}

double aligned(const EstimateResult& result, const Episode& episode) {
  return aligned_ate_rmse(result.poses, truth_of(episode), true);
}

double apart(const Vec3& a, const Vec3& b) {
  return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

Matrix identity(int n) {
  Matrix out = zeros(n, n);
  for (size_t i = 0; i < out.size(); ++i) out[i][i] = 1.0;
  return out;
}

}  // namespace

// --- core/similarity ---

TEST(SimilarityGraph, TheDerivativesMatchFiniteDifferences) {
  const Similarity3 a{1.3, so3_exp({0.3, -0.5, 0.2}), {1.0, 2.0, -1.0}};
  const Similarity3 b{0.8, so3_exp({-0.6, 0.1, 0.9}), {-0.4, 0.7, 2.0}};
  const Similarity3 z{0.7, so3_exp({0.2, 0.4, 0.5}), {0.3, -0.2, 0.6}};
  for (const bool with_scale : {true, false}) {
    const int dof = with_scale ? kSimilarityDof : kSimilarityDof - 1;
    const std::vector<Variable> variables{similarity_variable(a, false, with_scale),
                                          similarity_variable(b, false, with_scale)};
    const std::vector<Vector> values{variables[0].value, variables[1].value};
    const Residual residual = relative_similarity_residual(0, 1, z, identity(dof), with_scale);
    const Evaluation at = residual.evaluate(values);
    ASSERT_EQ(at.e.size(), static_cast<size_t>(dof));
    const double h = 1e-6;
    for (size_t k = 0; k < 2; ++k) {
      for (size_t c = 0; c < static_cast<size_t>(dof); ++c) {
        Vector delta(static_cast<size_t>(dof), 0.0);
        std::vector<Vector> ahead = values, behind = values;
        delta[c] = h;
        ahead[k] = variables[k].retract(values[k], delta);
        delta[c] = -h;
        behind[k] = variables[k].retract(values[k], delta);
        const Vector p = residual.evaluate(ahead).e, q = residual.evaluate(behind).e;
        for (size_t r = 0; r < p.size(); ++r) {
          EXPECT_NEAR(at.jacobians[k][r][c], (p[r] - q[r]) / (2.0 * h), 1e-8);
        }
      }
    }
  }
}

TEST(SimilarityGraph, ALoopDividesTheDriftOfTheScale) {
  const int n = 8;
  const Rotation turn = so3_exp({0.0, 0.0, 2.0 * kPi / n});
  const Similarity3 step{0.97, turn, {1.0, 0.0, 0.0}}, loop{1.0, turn, {1.0, 0.0, 0.0}};
  std::vector<Variable> variables;
  std::vector<Residual> edges;
  Similarity3 at;
  for (int i = 0; i < n; ++i) {
    variables.push_back(similarity_variable(at, i == 0));
    const bool last = i + 1 == n;
    edges.push_back(relative_similarity_residual(i, last ? 0 : i + 1, last ? loop : step,
                                                 identity(kSimilarityDof)));
    at = compose(at, step);
  }
  const Result result = optimize(variables, edges);
  double smallest = 1.0;
  for (const Vector& v : result.state) smallest = std::min(smallest, to_similarity(v).s);
  EXPECT_GT(smallest, 0.95);  // 0.97^7 = 0.81 without the loop
  const Similarity3 same = compose(step, inverse(step));
  EXPECT_NEAR(same.s, 1.0, 1e-15);
  EXPECT_NEAR(apart(same.t, {0.0, 0.0, 0.0}), 0.0, 1e-15);
}

// --- the published runs ---

TEST(VisualSlam, MatchesThePythonRunsBitForBit) {
  const Episode episode = demo::episode_of(scenario());
  VisualOdometry odometry(params_of("visual_odometry", episode, {}));
  const auto a = evaluate(odometry.run(episode, nullptr), episode);
  EXPECT_DOUBLE_EQ(a.at("ate_rmse"), 0.017494702888387077);
  EXPECT_DOUBLE_EQ(a.at("rpe_rmse"), 0.01643459053446802);
  EXPECT_TRUE(odometry.lost().empty());

  OrbSlam slam(params_of("orb_slam", episode, {}));
  const auto b = evaluate(slam.run(episode, nullptr), episode);
  EXPECT_DOUBLE_EQ(b.at("ate_rmse"), 0.02789279670103378);
  EXPECT_DOUBLE_EQ(b.at("rpe_rmse"), 0.014366453063211966);
  // Keyframe 0 defines the world frame, also after several loop closures.
  ASSERT_GE(slam.loops().size(), 2u);
  EXPECT_NEAR(apart(slam.map().keyframes[0].pose.t, episode.steps[0].camera_gt.t), 0.0, 1e-12);
}

TEST(VisualSlam, ExactPixelsGiveTheTrueTrajectory) {
  const Episode episode = demo::episode_of(exact_scenario());
  VisualOdometry odometry(params_of("visual_odometry", episode, {}));
  OrbSlam slam(params_of("orb_slam", episode, {}));
  EXPECT_LT(evaluate(odometry.run(episode, nullptr), episode).at("ate_rmse"), 1e-6);
  EXPECT_LT(evaluate(slam.run(episode, nullptr), episode).at("ate_rmse"), 1e-6);
}

TEST(VisualSlam, OneCameraLeavesTheScaleOpen) {
  Episode episode = demo::episode_of(exact_scenario());
  episode.steps.resize(16);
  std::vector<Vec3> truth;
  for (const Step& step : episode.steps) truth.push_back(step.camera_gt.t);
  std::vector<double> scales;
  for (const double length : {0.2, 0.6}) {
    VisualOdometry mono(
        params_of("visual_odometry", episode,
                  {{"camera_mode", std::string("monocular")}, {"first_translation", length}}));
    mono.run(episode, nullptr);
    std::vector<Vec3> centers;
    for (const Pose3& pose : mono.camera_poses()) centers.push_back(pose.t);
    const Similarity3 fit = align_points(centers, truth, true);
    for (size_t i = 0; i < truth.size(); ++i) {
      EXPECT_LT(apart(act(fit, centers[i]), truth[i]), 1e-4);
    }
    scales.push_back(fit.s);
  }
  EXPECT_NEAR(scales[0] / scales[1], 3.0, 3e-3);
}

TEST(VisualSlam, AdjustmentKeepsTheLengthOfTheStart) {
  // The window covers the whole map, so only keyframe 0 is fixed and noisy pixels leave the
  // scale open in every adjustment.
  Episode episode = demo::episode_of(scenario());
  episode.steps.resize(14);
  VisualOdometry mono(params_of(
      "visual_odometry", episode,
      {{"camera_mode", std::string("monocular")}, {"window", 50}, {"first_translation", 0.4}}));
  mono.run(episode, nullptr);
  const std::vector<Keyframe>& keyframes = mono.map().keyframes;
  ASSERT_GT(keyframes.size(), 6u);
  EXPECT_TRUE(std::any_of(keyframes.begin() + 1, keyframes.end(), [&](const Keyframe& k) {
    return std::abs(apart(keyframes[0].pose.t, k.pose.t) - 0.4) < 1e-12;
  }));
}

TEST(VisualSlam, ALoopClosureCorrectsTheDriftOfTheScale) {
  const Episode episode = demo::episode_of(scenario());
  const std::string monocular = "monocular";
  OrbSlam open(params_of("orb_slam", episode, {{"camera_mode", monocular}, {"loop_closing", false}}));
  OrbSlam closed(params_of("orb_slam", episode, {{"camera_mode", monocular}}));
  const double before = aligned(open.run(episode, nullptr), episode);
  const double after = aligned(closed.run(episode, nullptr), episode);
  EXPECT_TRUE(open.loops().empty());
  EXPECT_TRUE(std::any_of(closed.loops().begin(), closed.loops().end(),
                          [](const Loop& l) { return std::abs(l.corrected.s - 1.0) > 0.03; }));
  EXPECT_LT(after, 0.5 * before);
}

TEST(VisualSlam, TheGraphsFollowFromSharedPoints) {
  Episode episode = demo::episode_of(scenario());
  episode.steps.resize(12);
  OrbSlam slam(params_of("orb_slam", episode, {{"loop_closing", false}}));
  slam.run(episode, nullptr);
  const auto points = [&](int k) {
    std::set<int> out;
    for (const int p : slam.map().keyframes[static_cast<size_t>(k)].points) {
      if (p >= 0) out.insert(p);
    }
    return out;
  };
  const int count = static_cast<int>(slam.map().keyframes.size());
  for (int k = 0; k < count; ++k) {
    const std::set<int> mine = points(k);
    for (const auto& [shared, i] : slam.covisible(k, 1)) {
      const std::set<int> other = points(i);
      const auto both = std::count_if(mine.begin(), mine.end(),
                                      [&](int p) { return other.count(p) > 0; });
      EXPECT_EQ(shared, both);
    }
  }
  const auto edges = slam.essential_graph();
  for (int k = 1; k < count; ++k) {
    const std::pair<int, int> tree{slam.parents()[static_cast<size_t>(k)], k};
    EXPECT_NE(std::find(edges.begin(), edges.end(), tree), edges.end());
  }
}

TEST(VisualSlam, BlindFramesAndMissingParallax) {
  Episode episode = demo::episode_of(exact_scenario());
  episode.steps.resize(10);
  Episode blind = episode;
  blind.steps[4].features.clear();
  VisualOdometry stereo(params_of("visual_odometry", blind, {}));
  EXPECT_LT(evaluate(stereo.run(blind, nullptr), blind).at("ate_rmse"), 0.05);
  EXPECT_EQ(stereo.lost(), std::vector<int>{4});

  for (Step& step : episode.steps) step.features = episode.steps[0].features;
  VisualOdometry mono(
      params_of("visual_odometry", episode,
                {{"camera_mode", std::string("monocular")}, {"first_translation", 0.3}}));
  EXPECT_EQ(mono.run(episode, nullptr).poses.size(), 10u);
  EXPECT_TRUE(mono.map().keyframes.empty());
}

TEST(VisualSlam, ALongLossKeepsTheLastMotion) {
  Episode episode = demo::episode_of(exact_scenario());
  for (size_t t = 8; t < episode.steps.size(); ++t) episode.steps[t].features.clear();
  VisualOdometry mono(
      params_of("visual_odometry", episode, {{"camera_mode", std::string("monocular")}}));
  mono.run(episode, nullptr);
  ASSERT_EQ(mono.lost().size(), episode.steps.size() - 8);
  const std::vector<Pose3> poses = mono.camera_poses();
  const Pose3 first = compose(inverse(poses[6]), poses[7]);
  const Pose3 last = compose(inverse(poses[poses.size() - 2]), poses.back());
  for (size_t i = 0; i < 9; ++i) EXPECT_NEAR(last.r[i], first.r[i], 1e-9);
  for (size_t i = 0; i < 3; ++i) EXPECT_NEAR(last.t[i], first.t[i], 1e-9);
}

TEST(VisualSlam, RefusesWhatItCannotUse) {
  const Episode episode = demo::episode_of(scenario());
  EXPECT_THROW(described(Feature{}), std::invalid_argument);
  Episode without = episode;
  without.body_camera.reset();
  OrbSlam slam(params_of("orb_slam", episode, {}));
  EXPECT_THROW(slam.run(without, nullptr), std::invalid_argument);
  EXPECT_EQ(slam.required_capabilities().count(Capability::CAMERA_STEREO), 1u);
  ParamSet params = params_of("orb_slam", episode, {});
  EXPECT_THROW(params.set("camera_mode", std::string("rgbd")), std::runtime_error);
  EXPECT_THROW(params.set("vocabulary_branching", 1), std::runtime_error);
  EXPECT_THROW(params.set("search_radius", 0.0), std::runtime_error);
}
