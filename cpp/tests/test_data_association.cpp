// data_association tests - the C++ mirror of python/tests/test_data_association.py: the two
// landmarks at which the nearest neighbor contradicts itself, detections without a landmark
// and the same pinned results.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/libm.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/sim.hpp"
#include "slam/features/data_association.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

namespace {

using namespace slam::core;
using namespace slam::features;
// core has names of its own for these two.
using slam::features::Method;
using slam::features::Options;

const Vector kR{0.05 * 0.05, 0.03 * 0.03};
const Matrix kP{{0.04, 0.01, 0.002}, {0.01, 0.09, -0.004}, {0.002, -0.004, 0.02}};

Options options_of(const PoseEstimate& predicted, const std::vector<Point>& landmarks,
                   const std::vector<Detection>& seen) {
  Options options;
  for (const Detection& z : seen) options.push_back(compatible(predicted, landmarks, z, kR, 0.95));
  return options;
}

TEST(DataAssociation, TheNearestNeighborContradictsItselfUnderAHeadingError) {
  std::vector<Point> landmarks;
  std::vector<Detection> seen;
  for (double b : {0.125, -0.125}) {
    landmarks.push_back({2 * libm_cos(b), 2 * libm_sin(b)});
    seen.push_back({b - 0.2, 2.0});
  }
  const Matrix covariance{{0, 0, 0}, {0, 0, 0}, {0, 0, 0.15 * 0.15}};
  const Options options = options_of({{0, 0, 0}, covariance}, landmarks, seen);
  EXPECT_EQ(nearest_neighbor(options), (std::vector<int>{1, 1}));
  const Stack both = stacked(stacked({}, options[0][0].innovation, covariance, kR),
                             options[1][0].innovation, covariance, kR);
  EXPECT_NEAR(both.distance, 0.15 * 0.15 / 2 / 0.0459 + 0.25 * 0.25 / 2 / 0.0009, 1e-9);
  const Search found = joint_compatibility(options, covariance, kR, 0.95);
  EXPECT_EQ(found.pairs, (std::vector<int>{0, 1}));
  EXPECT_NEAR(found.distance, 2 * 0.2 * 0.2 / 0.0459, 1e-9);
}

TEST(DataAssociation, ADetectionFarFromEveryLandmarkStaysUnpaired) {
  const Options options = options_of({{0, 0, 0}, kP}, {{3.0, 0.0}}, {{3.0, 1.0}});
  EXPECT_EQ(nearest_neighbor(options), std::vector<int>{kUnpaired});
  EXPECT_EQ(joint_compatibility(options, kP, kR, 0.95).pairs, std::vector<int>{kUnpaired});
  EXPECT_TRUE(joint_compatibility({}, kP, kR, 0.95).pairs.empty());
}

TEST(DataAssociation, PinnedDrives) {
  slam::maps::Scenario sc = slam::maps::load_scenario(
      slam::test::repo_path("maps/scenarios/office01_unknown_ids.yaml"));
  const Episode episode = build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor,
                                        &sc.landmarks, sc.sigma_xy, 0.14, 7);
  std::vector<Frame> frames;
  for (const Step& s : episode.steps) {
    frames.push_back({s.has_odom ? std::optional<Twist>(s.odom) : std::nullopt, s.detections,
                      s.detection_ids});
  }
  const PoseEstimate start{episode.steps[0].gt, zeros(3, 3)};
  const Matrix q{{0.05 * 0.05, 0, 0}, {0, 0.05 * 0.05, 0}, {0, 0, 0.14 * 0.14}};
  auto last = [&](Method method) {
    return localize(frames, episode.landmarks, start, q, kR, method, 0.95).back();
  };
  const Tracked nearest = last(Method::NEAREST);
  EXPECT_EQ(nearest.estimate.pose.x, 10.099949529820542);
  EXPECT_EQ(nearest.estimate.pose.theta, 0.007455504958073459);
  EXPECT_EQ(nearest.pairs, (std::vector<int>{5, 9, 7, -1, 4}));
  const Tracked joint = last(Method::JOINT);
  EXPECT_EQ(joint.estimate.pose.x, 10.09995857047682);
  EXPECT_EQ(joint.estimate.covariance[0][2], -0.00017942479692418243);
  EXPECT_EQ(joint.pairs, (std::vector<int>{5, 9, 7, -1, 4}));
  EXPECT_LT(std::abs(last(Method::GIVEN).estimate.pose.x - episode.steps.back().gt.x), 0.2);
}

}  // namespace
