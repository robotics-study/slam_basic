// Pose graph and factor graph estimators — the C++ mirror of test_spa.py, test_graphslam.py
// and test_robust_backend.py: closed-form special cases, the noise-free limit, weights
// against their losses, and accuracies pinned to the Python values.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/params.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/trace.hpp"
#include "slam/graph_based/graphslam.hpp"
#include "slam/graph_based/pairwise_consistency.hpp"
#include "slam/graph_based/robust_backend.hpp"
#include "slam/graph_based/robust_loss.hpp"
#include "slam/graph_based/spa.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;
using namespace slam::graph_based;
using slam::maps::Scenario;

namespace {

constexpr double kPhi = 11.345;

ParamSet config(const std::string& name) {
  return ParamSet::from_yaml(slam::test::repo_path("configs/graph_based/" + name + ".yaml"));
}

Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

Episode episode_of(const Scenario& sc) {
  return build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor,
                       sc.has_landmarks ? &sc.landmarks : nullptr, sc.sigma_xy, sc.sigma_theta,
                       sc.seed, sc.has_loops ? &sc.loops : nullptr);
}

template <typename EstimatorT>
std::map<std::string, double> metrics_of(const ParamSet& params, const Episode& episode) {
  EstimatorT estimator(params);
  return evaluate(estimator.run(episode, nullptr), episode);
}

int count(const std::string& text, const std::string& what) {
  int n = 0;
  for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) ++n;
  return n;
}

}  // namespace

TEST(Spa, LineWithEqualInformationSpreadsTheLoopErrorEvenly) {
  // Odometry says 1 + 1, the loop says 2.3: three equal edges share the error 0.3.
  for (const char* method : {"lm", "gn"}) {
    ParamSet params = config("spa");
    for (const char* key : {"x0", "y0", "theta_deg"}) params.set(key, 0.0);
    params.set("method", std::string(method));
    Spa spa(params);
    std::vector<Step> steps(3);
    for (int t = 0; t < 3; ++t) {
      Step& step = steps[static_cast<size_t>(t)];
      step.t = t;
      step.has_odom = t > 0;
      step.odom = {1.0, 0.0, 0.0};
      step.has_loops = true;
      if (t == 2) step.loops = {{0, {2.3, 0.0, 0.0}}};
      spa.update(step, nullptr);
    }
    const std::vector<Pose> poses = spa.finalize(nullptr).poses;
    EXPECT_NEAR(poses[1].x, 1.1, 1e-9);
    EXPECT_NEAR(poses[2].x, 2.2, 1e-9);
  }
}

TEST(Spa, RecoversGroundTruthWithoutNoise) {
  Scenario sc = scenario("loop01_ring");
  sc.sigma_xy = sc.sigma_theta = sc.loops.sigma_xy = sc.loops.sigma_theta = 0.0;
  EXPECT_LT(metrics_of<Spa>(config("spa"), episode_of(sc)).at("ate_rmse"), 1e-9);
}

TEST(Spa, RingAccuracyIsPinned) {
  const Episode episode = episode_of(scenario("loop01_ring"));
  EXPECT_NEAR(metrics_of<Spa>(config("spa"), episode).at("ate_rmse"), 0.22125457395892176, 1e-12);
  ParamSet none = config("spa");
  none.set("max_iterations", 0);
  EXPECT_NEAR(metrics_of<Spa>(none, episode).at("ate_rmse"), 0.29427897349409604, 1e-12);
}

TEST(Spa, TraceHoldsTheGraphAndOneTrajectoryPerIterate) {
  const Episode episode = episode_of(scenario("loop01_ring"));
  std::ostringstream os;
  TraceRecorder recorder(os);
  Spa spa(config("spa"));
  spa.run(episode, &recorder);
  EXPECT_EQ(count(os.str(), "\"constraint_added\""), 60);
  EXPECT_EQ(count(os.str(), "\"loop\":true"), 2);
  EXPECT_GT(count(os.str(), "\"trajectory_found\""), 3);
  EXPECT_EQ(count(os.str(), "loop_weights"), 0);
}

TEST(GraphSlam, RecoversPosesAndLandmarksWithoutNoise) {
  Scenario sc = scenario("loop01_ring");
  sc.sigma_xy = sc.sigma_theta = sc.sensor.sigma_range = sc.sensor.sigma_bearing = 0.0;
  const auto metrics = metrics_of<GraphSlam>(config("graphslam"), episode_of(sc));
  EXPECT_LT(metrics.at("ate_rmse"), 1e-9);
  EXPECT_LT(metrics.at("landmark_rmse"), 1e-9);
}

TEST(GraphSlam, RingAccuracyIsPinned) {
  const Episode episode = episode_of(scenario("loop01_ring"));
  const auto metrics = metrics_of<GraphSlam>(config("graphslam"), episode);
  EXPECT_NEAR(metrics.at("ate_rmse"), 0.160644373849695, 1e-9);
  EXPECT_NEAR(metrics.at("landmark_rmse"), 0.13706333871206886, 1e-9);
}

TEST(GraphSlam, PriorWidthChangesTheCovarianceButNotTheEstimate) {
  const Episode episode = episode_of(scenario("loop01_ring"));
  ParamSet wide = config("graphslam");
  wide.set("prior_sigma_xy", 0.5);
  wide.set("prior_sigma_theta", 0.2);
  GraphSlam a(config("graphslam")), b(wide);
  const EstimateResult ra = a.run(episode, nullptr), rb = b.run(episode, nullptr);
  for (size_t t = 0; t < ra.poses.size(); ++t) {
    EXPECT_NEAR(ra.poses[t].x, rb.poses[t].x, 1e-6);
    EXPECT_NEAR(ra.poses[t].y, rb.poses[t].y, 1e-6);
  }
  for (size_t k = 0; k < 4; ++k) {
    EXPECT_EQ(ra.landmarks[k].id, static_cast<int>(k));
    EXPECT_GT(rb.landmarks[k].sx, ra.landmarks[k].sx);
  }
}

TEST(RobustLoss, WeightIsTheDerivativeOfTheLoss) {
  using F = std::function<double(double)>;
  const std::vector<std::pair<F, F>> pairs = {
      {[](double c) { return huber(c, kPhi); },
       [](double c) { return c <= kPhi ? c : 2.0 * std::sqrt(kPhi * c) - kPhi; }},
      {[](double c) { return cauchy(c, kPhi); },
       [](double c) { return kPhi * std::log(1.0 + c / kPhi); }},
      {[](double c) { return dynamic_covariance_scaling(c, kPhi); },
       [](double c) { return c <= kPhi ? c : kPhi * (3.0 * c - kPhi) / (kPhi + c); }}};
  for (const auto& [weight, loss] : pairs) {
    for (double chi2 : {0.5, 5.0, 11.0, 12.0, 50.0, 5000.0}) {
      const double h = 1e-5 * chi2;
      const double slope = (loss(chi2 + h) - loss(chi2 - h)) / (2.0 * h);
      EXPECT_NEAR(weight(chi2) / slope, 1.0, 1e-6);
    }
  }
}

TEST(RobustLoss, MaxMixtureSwitchesAtTheEqualityOfBothComponents) {
  const double w = 0.1, s = 1e-7;
  const double at = (2.0 * std::log((1.0 - w) / w) - 3.0 * std::log(s)) / (1.0 - s);
  EXPECT_NEAR(at, 52.75, 0.01);
  EXPECT_EQ(max_mixture(at - 1e-6, w, s), 1.0);
  EXPECT_EQ(max_mixture(at + 1e-6, w, s), s);
}

TEST(RobustLoss, GncEndsInTruncatedLeastSquares) {
  GraduatedNonConvexity gnc(kPhi);
  EXPECT_EQ(gnc.weights(0, {1e6, 0.0}), (Vector{1.0, 1.0}));
  const Vector first = gnc.weights(1, {1e4, 1.0});
  EXPECT_LT(first[0], 1e-3);
  EXPECT_GT(first[1], first[0]);
  Vector last;
  for (int k = 2; k < 60; ++k) last = gnc.weights(k, {kPhi * 1.01, kPhi * 0.99});
  EXPECT_EQ(last, (Vector{0.0, 1.0}));
  GraduatedNonConvexity calm(kPhi);
  EXPECT_EQ(calm.weights(1, {1.0, 2.0}), (Vector{1.0, 1.0}));
  EXPECT_EQ(calm.weights(2, {1e9, 2.0}), (Vector{1.0, 1.0}));
}

TEST(PairwiseConsistency, LoopErrorVanishesForExactMeasurements) {
  const std::vector<Twist> steps(40, Twist{0.5, 0.0, 0.1});
  std::vector<Pose> poses{{0.0, 0.0, 0.0}};
  for (const Twist& u : steps) poses.push_back(pose_compose(poses.back(), u));
  Odometry odometry(steps, diagonal({1e-4, 1e-4, 1e-6}));
  const Loop a{2, 30, pose_minus(poses[2], poses[30])};
  Loop b{8, 38, pose_minus(poses[8], poses[38])};
  const Matrix covariance = diagonal({1e-4, 1e-4, 1e-5});
  EXPECT_LT(loop_error(a, b, odometry, covariance), 1e-18);
  b.d.dx += 1.0;
  EXPECT_GT(loop_error(a, b, odometry, covariance), kPhi);
}

TEST(PairwiseConsistency, MaximumCliqueMatchesExhaustiveSearch) {
  Rng rng(11);
  for (double density : {0.3, 0.6, 0.9}) {
    for (int trial = 0; trial < 10; ++trial) {
      const size_t n = 10;
      std::vector<std::vector<bool>> adjacent(n, std::vector<bool>(n, false));
      for (size_t a = 0; a < n; ++a) {
        for (size_t b = a + 1; b < n; ++b) {
          adjacent[a][b] = adjacent[b][a] = rng.bernoulli(density);
        }
      }
      size_t best = 0;
      for (unsigned mask = 0; mask < (1u << n); ++mask) {
        bool clique = true;
        size_t size = 0;
        for (size_t a = 0; a < n; ++a) {
          if (!(mask >> a & 1u)) continue;
          ++size;
          for (size_t b = a + 1; b < n; ++b) {
            if ((mask >> b & 1u) && !adjacent[a][b]) clique = false;
          }
        }
        if (clique) best = std::max(best, size);
      }
      EXPECT_EQ(maximum_clique(adjacent).size(), best);
    }
  }
}

TEST(RobustBackend, AccuracyWithWrongLoopClosuresIsPinned) {
  const Episode episode = episode_of(scenario("loop01_wrong_loops"));
  const std::map<std::string, double> pinned = {
      {"quadratic", 6.30248}, {"huber", 2.68265},       {"cauchy", 0.27873}, {"switchable", 0.28524},
      {"dcs", 0.28707},       {"max_mixture", 0.28710}, {"gnc", 0.28710},    {"pcm", 0.28710}};
  for (const auto& [method, ate] : pinned) {
    ParamSet params = config("robust_backend");
    params.set("method", method);
    EXPECT_NEAR(metrics_of<RobustBackend>(params, episode).at("ate_rmse"), ate, 2e-5) << method;
  }
}

TEST(RobustBackend, ConsistentWrongLoopsDefeatPairwiseConsistencyOnly) {
  const Episode episode = episode_of(scenario("loop01_ambiguous_places"));
  ParamSet params = config("robust_backend");
  EXPECT_LT(metrics_of<RobustBackend>(params, episode).at("ate_rmse"), 0.5);
  params.set("method", std::string("pcm"));
  EXPECT_GT(metrics_of<RobustBackend>(params, episode).at("ate_rmse"), 5.0);
}

TEST(GraphBackends, ConfigValidation) {
  EXPECT_THROW(config("spa").set("sigma_xy", 0.0), std::runtime_error);
  EXPECT_THROW(config("graphslam").set("prior_sigma_xy", 0.0), std::runtime_error);
  EXPECT_THROW(config("robust_backend").set("method", std::string("tukey")), std::runtime_error);
}
