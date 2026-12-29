// fastslam_1 contract tests: the C++ mirror of python/tests/test_fastslam_1.py. The theory
// checks that need numerical integration or numpy live in the Python file. Here the same
// invariants are checked with closed forms, and the pinned scenario numbers show that both
// languages compute the same bits.

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/params.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/trace.hpp"
#include "slam/filter_based/ekf_slam.hpp"
#include "slam/filter_based/fastslam_1.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using slam::core::Detection;
using slam::core::Episode;
using slam::core::EstimateResult;
using slam::core::kPi;
using slam::core::LandmarkObs;
using slam::core::ParamSet;
using slam::core::Pose;
using slam::core::Rng;
using slam::core::Step;
using slam::core::TraceRecorder;
using slam::core::Twist;
using slam::filter_based::EkfSlam;
using slam::filter_based::FastSlam1;
using slam::filter_based::LandmarkGaussian;
using slam::filter_based::LandmarkTree;

namespace {

ParamSet params(const std::string& algo = "fastslam_1") {
  return ParamSet::from_yaml(slam::test::repo_path("configs/filter_based/" + algo + ".yaml"));
}

ParamSet at_origin(int particles) {
  ParamSet p = params();
  p.set("n_particles", particles);
  p.set("x0", 0.0);
  p.set("y0", 0.0);
  return p;
}

Episode episode(const std::string& name, bool exact_odom = false) {
  const slam::maps::Scenario sc =
      slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
  return slam::core::build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor, &sc.landmarks,
                                   exact_odom ? 0.0 : sc.sigma_xy,
                                   exact_odom ? 0.0 : sc.sigma_theta, sc.seed);
}

Step observing(int t, std::vector<LandmarkObs> obs) {
  Step step;
  step.t = t;
  step.has_obs = true;
  step.obs = std::move(obs);
  return step;
}

Step detecting(int t, std::vector<Detection> detections) {
  Step step;
  step.t = t;
  step.has_detections = true;
  step.detection_ids.assign(detections.size(), 0);
  step.detections = std::move(detections);
  return step;
}

LandmarkGaussian leaf(double v) { return {v, -v, 1.0, 0.0, 1.0}; }

bool same(const LandmarkGaussian& a, const LandmarkGaussian& b) {
  return a.x == b.x && a.y == b.y && a.s00 == b.s00 && a.s01 == b.s01 && a.s11 == b.s11;
}

void collect(const std::shared_ptr<const LandmarkTree::Node>& node,
             std::set<const LandmarkTree::Node*>& out) {
  if (!node) return;
  out.insert(node.get());
  collect(node->left, out);
  collect(node->right, out);
}

struct Probe : FastSlam1 {
  using FastSlam1::corrected;
  using FastSlam1::FastSlam1;
  using FastSlam1::initial;
  using FastSlam1::maps_;
  using FastSlam1::particles_;
  using FastSlam1::resample;
  using FastSlam1::reweight;
  using FastSlam1::rng_;
  using FastSlam1::threshold_;
  using FastSlam1::w_;
};

}  // namespace

TEST(FastSlam1, ConfigDefaultsAndRangeValidation) {
  ParamSet p = params();
  EXPECT_EQ(p.algorithm(), "fastslam_1");
  EXPECT_EQ(p.section(), "filter_based");
  EXPECT_EQ(p.scenarios(), (std::vector<std::string>{"office01_landmarks", "loop01_ring",
                                                     "office01_unknown_ids"}));
  EXPECT_EQ(p.get_int("n_particles"), 100);
  EXPECT_EQ(p.get_float("resample_threshold"), 0.5);
  EXPECT_EQ(p.get_float("new_landmark_likelihood"), 0.03);
  EXPECT_THROW(p.set("n_particles", 0), std::runtime_error);
  EXPECT_THROW(p.set("resample_threshold", 1.5), std::runtime_error);
  EXPECT_THROW(p.set("sigma_bearing", 0.0), std::runtime_error);
  EXPECT_THROW(p.set("new_landmark_likelihood", 0.0), std::runtime_error);
}

TEST(FastSlam1, TreeAgreesWithAVectorAndStaysBalanced) {
  LandmarkTree tree;
  std::vector<LandmarkGaussian> plain;
  Rng rng = slam::core::substream(3, slam::core::Stream::ESTIMATOR);
  for (int k = 0; k < 200; ++k) {
    if (plain.empty() || rng.uniform01() < 0.4) {
      tree = tree.appended(leaf(k));
      plain.push_back(leaf(k));
    } else {
      const int slot = static_cast<int>(rng.uniform01() * static_cast<double>(plain.size()));
      tree = tree.replaced(slot, leaf(k));
      plain[static_cast<size_t>(slot)] = leaf(k);
    }
    ASSERT_EQ(tree.size(), static_cast<int>(plain.size()));
    ASSERT_EQ(tree.depth(),
              static_cast<int>(std::ceil(std::log2(static_cast<double>(plain.size())))));
    for (int s = 0; s < tree.size(); ++s) {
      ASSERT_TRUE(same(tree.get(s), plain[static_cast<size_t>(s)]));
    }
  }
}

TEST(FastSlam1, TreeUpdateCopiesOnePathAndLeavesTheOldTreeValid) {
  LandmarkTree old;
  for (int k = 0; k < 8; ++k) old = old.appended(leaf(k));
  const LandmarkTree updated = old.replaced(2, leaf(99.0));
  std::set<const LandmarkTree::Node*> before, after, created;
  collect(old.root(), before);
  collect(updated.root(), after);
  std::set_difference(after.begin(), after.end(), before.begin(), before.end(),
                      std::inserter(created, created.begin()));
  EXPECT_EQ(before.size(), 15u);
  EXPECT_EQ(created.size(), 4u);  // the leaf and the 3 inner nodes above it
  EXPECT_TRUE(same(old.get(2), leaf(2.0)));
  EXPECT_TRUE(same(updated.get(2), leaf(99.0)));
}

TEST(FastSlam1, NewLandmarkAndUpdateMatchTheClosedForms) {
  const Probe est(params());
  // Straight ahead of the robot the axes separate: σ_r² along x, r²σ_b² along y.
  const LandmarkGaussian lm = est.initial(Pose{1.0, 2.0, 0.0}, Detection{0.0, 3.0});
  EXPECT_DOUBLE_EQ(lm.x, 4.0);
  EXPECT_DOUBLE_EQ(lm.y, 2.0);
  EXPECT_DOUBLE_EQ(lm.s00, 0.05 * 0.05);
  EXPECT_DOUBLE_EQ(lm.s11, 9.0 * (0.03 * 0.03));
  EXPECT_EQ(lm.s01, 0.0);
  // A second observation of the same quality halves both variances and moves the mean half way.
  const auto [updated, ll] = est.corrected(Pose{1.0, 2.0, 0.0}, lm, Detection{0.0, 3.1});
  EXPECT_NEAR(updated.x, 4.05, 1e-12);
  EXPECT_NEAR(updated.s00, 0.5 * lm.s00, 1e-15);
  EXPECT_NEAR(updated.s11, 0.5 * lm.s11, 1e-15);
  const double det = (2.0 * 0.0025) * (2.0 * 0.0009);
  EXPECT_NEAR(ll, -0.5 * (0.01 / 0.005 + std::log(det)), 1e-9);
}

TEST(FastSlam1, NewLandmarksDoNotChangeTheWeights) {
  Probe est(at_origin(20));
  Step move = observing(1, {{4, 0.3, 2.0}});
  move.has_odom = true;
  move.odom = Twist{0.4, 0.0, 0.0};
  est.update(move, nullptr);
  for (const double w : est.w_) EXPECT_EQ(w, 1.0 / 20.0);
  est.threshold_ = 0.0;
  move.t = 2;
  est.update(move, nullptr);
  EXPECT_GT(std::set<double>(est.w_.begin(), est.w_.end()).size(), 1u);
}

TEST(FastSlam1, SystematicResamplingKeepsExpectedCounts) {
  Probe est(at_origin(8));
  est.threshold_ = 1.0;
  const std::vector<double> weights{0.4, 0.05, 0.05, 0.3, 0.0, 0.1, 0.05, 0.05};
  est.w_ = weights;
  const auto ancestors = est.resample();
  ASSERT_TRUE(ancestors.has_value());
  EXPECT_TRUE(std::is_sorted(ancestors->begin(), ancestors->end()));
  for (int i = 0; i < 8; ++i) {
    const auto n = std::count(ancestors->begin(), ancestors->end(), i);
    EXPECT_GE(n, std::floor(8.0 * weights[static_cast<size_t>(i)]));
    EXPECT_LE(n, std::ceil(8.0 * weights[static_cast<size_t>(i)]));
  }
  est.threshold_ = 0.0;
  EXPECT_FALSE(est.resample().has_value());
}

TEST(FastSlam1, WeightsSurviveLikelihoodsThatUnderflow) {
  Probe est(at_origin(3));
  est.reweight({-5000.0, -5001.0, -9000.0});
  EXPECT_NEAR(est.w_[0], 1.0 / (1.0 + std::exp(-1.0)), 1e-12);
  est.w_ = {0.0, 0.0, 1.0};
  est.reweight({0.0, -1.0, -9000.0});
  EXPECT_EQ(est.w_, (std::vector<double>{0.0, 0.0, 1.0}));
}

TEST(FastSlam1, DrawOrderIsXYThetaPerParticle) {
  ParamSet p = at_origin(3);
  p.set("seed", 7);
  Probe est(p);
  est.update(observing(0, {}), nullptr);  // t = 0 draws nothing
  Step move = observing(1, {});
  move.has_odom = true;
  move.odom = Twist{0.4, 0.1, 0.2};
  est.update(move, nullptr);
  Rng rng = slam::core::substream(7, slam::core::Stream::ESTIMATOR);
  for (const Pose& got : est.particles_) {
    const double ex = rng.gaussian(0.0, 0.05);
    const double ey = rng.gaussian(0.0, 0.05);
    const double et = rng.gaussian(0.0, 0.035);
    const Pose want =
        slam::core::pose_compose(Pose{0.0, 0.0, 0.0}, Twist{0.4 + ex, 0.1 + ey, 0.2 + et});
    EXPECT_EQ(got.x, want.x);
    EXPECT_EQ(got.y, want.y);
    EXPECT_EQ(got.theta, want.theta);
  }
  EXPECT_EQ(est.rng_.next_u64(), rng.next_u64());
}

TEST(FastSlam1, KnownTrajectoryReducesToTheLandmarkEkfsOfEkfSlam) {
  const Episode ep = episode("office01_landmarks", true);
  ParamSet p = params();
  p.set("n_particles", 5);
  ParamSet q = params("ekf_slam");
  for (ParamSet* s : {&p, &q}) {
    s->set("sigma_xy", 0.0);
    s->set("sigma_theta", 0.0);
  }
  FastSlam1 est(p);
  EkfSlam ekf(q);
  const EstimateResult a = est.run(ep, nullptr);
  const EstimateResult b = ekf.run(ep, nullptr);
  for (size_t t = 0; t < ep.steps.size(); ++t) {
    EXPECT_NEAR(a.poses[t].x, ep.steps[t].gt.x, 1e-12);
    EXPECT_NEAR(a.poses[t].y, ep.steps[t].gt.y, 1e-12);
  }
  ASSERT_EQ(a.landmarks.size(), b.landmarks.size());
  for (size_t k = 0; k < a.landmarks.size(); ++k) {
    EXPECT_EQ(a.landmarks[k].id, b.landmarks[k].id);
    EXPECT_NEAR(a.landmarks[k].x, b.landmarks[k].x, 1e-9);
    EXPECT_NEAR(a.landmarks[k].y, b.landmarks[k].y, 1e-9);
    EXPECT_NEAR(a.landmarks[k].sx, b.landmarks[k].sx, 1e-9);
    EXPECT_NEAR(a.landmarks[k].sy, b.landmarks[k].sy, 1e-9);
  }
}

TEST(FastSlam1, AssociationDependsOnThePoseOfTheParticle) {
  Probe est(at_origin(2));
  est.threshold_ = 0.0;
  est.update(detecting(0, {{0.0, 3.0}, {0.3, 3.0}}), nullptr);
  EXPECT_EQ(est.maps_[0].size(), 2);  // landmarks added in a step are no candidates in it
  const LandmarkTree before = est.maps_[0];
  est.particles_ = {Pose{0.0, 0.0, 0.0}, Pose{0.0, 0.0, 0.3}};
  est.update(detecting(1, {{0.0, 3.0}}), nullptr);
  EXPECT_FALSE(same(est.maps_[0].get(0), before.get(0)));
  EXPECT_TRUE(same(est.maps_[0].get(1), before.get(1)));
  EXPECT_TRUE(same(est.maps_[1].get(0), before.get(0)));
  EXPECT_FALSE(same(est.maps_[1].get(1), before.get(1)));
}

TEST(FastSlam1, ThresholdIsTheWeightOfANewLandmark) {
  Probe est(at_origin(2));
  est.threshold_ = 0.0;
  est.update(detecting(0, {{0.0, 3.0}}), nullptr);
  const LandmarkGaussian lm = est.maps_[0].get(0);
  est.particles_ = {Pose{0.0, 0.0, 0.0}, Pose{0.0, 0.0, 1.0}};
  const double ll = est.corrected(est.particles_[0], lm, Detection{0.0, 3.0}).second;
  est.update(detecting(1, {{0.0, 3.0}}), nullptr);
  EXPECT_EQ(est.maps_[0].size(), 1);
  EXPECT_EQ(est.maps_[1].size(), 2);
  EXPECT_NEAR(est.w_[1] / est.w_[0], 0.03 / (std::exp(ll) / (2.0 * kPi)), 1e-12);
}

TEST(FastSlam1, TraceEventsPerStep) {
  ParamSet p = params();
  p.set("resample_threshold", 1.0);
  std::ostringstream os;
  TraceRecorder rec(os);
  FastSlam1 est(p);
  est.run(episode("office01_landmarks"), &rec);
  std::istringstream in(os.str());
  std::string line;
  const std::vector<std::string> order{"step_observed", "pose_estimated", "particles_updated",
                                       "particle_maps_updated", "landmarks_updated"};
  size_t n = 0, resampled = 0;
  for (; std::getline(in, line); ++n) {
    EXPECT_NE(line.find("\"event\":\"" + order[n % 5] + "\""), std::string::npos);
    resampled += line.find("\"ancestors\":[") != std::string::npos ? 1 : 0;
  }
  EXPECT_EQ(n, 125u);
  EXPECT_EQ(resampled, 24u);  // every step that saw a known landmark
}

TEST(FastSlam1, ScenarioMetricsArePinnedToThePythonValues) {
  const auto run = [](const std::string& name, ParamSet p) {
    const Episode ep = episode(name);
    FastSlam1 est(std::move(p));
    return slam::core::evaluate(est.run(ep, nullptr), ep);
  };
  auto m = run("office01_landmarks", params());
  EXPECT_DOUBLE_EQ(m.at("ate_rmse"), 0.107963933672663);
  EXPECT_DOUBLE_EQ(m.at("rpe_rmse"), 0.05718206841523717);
  EXPECT_DOUBLE_EQ(m.at("landmark_rmse"), 0.11996018052586054);

  ParamSet ring = params();
  ring.set("x0", 1.875);
  ring.set("y0", 1.375);
  ring.set("theta_deg", 90.0);
  m = run("loop01_ring", ring);
  EXPECT_DOUBLE_EQ(m.at("ate_rmse"), 0.18861080691335352);
  EXPECT_DOUBLE_EQ(m.at("landmark_rmse"), 0.09824217487050971);

  m = run("office01_unknown_ids", params());
  EXPECT_DOUBLE_EQ(m.at("ate_rmse"), 0.11335055197662114);
  EXPECT_EQ(m.count("landmark_rmse"), 0u);  // slots are not ground-truth ids
}
