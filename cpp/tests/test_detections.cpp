// Landmark detections of unknown correspondence: missed, false, shuffled — the C++ mirror
// of python/tests/test_detections.py.

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/sim.hpp"
#include "slam/core/types.hpp"
#include "test_util.hpp"

using slam::core::kPi;
using slam::core::Point;
using slam::core::SensorConfig;
using slam::core::Step;

namespace {

const std::vector<Point> kLandmarks{Point{2.5, 5.5}, Point{5.5, 2.5}, Point{8.5, 7.5}};

SensorConfig sensor(const std::string& type) {
  SensorConfig s;
  s.type = type;
  s.range_max = 20.0;
  s.sigma_range = 0.05;
  s.has_sigma_bearing = true;
  s.sigma_bearing = 0.03;
  return s;
}

std::vector<Step> steps_of(const SensorConfig& s, int n) {
  auto grid = slam::test::make_grid(std::vector<std::string>(12, std::string(12, '.')));
  return slam::core::build_episode(grid, {Point{1.5, 1.5}, Point{1.5 + 0.001 * n, 1.5}}, 0.001, s,
                                   &kLandmarks, 0.0, 0.0, 42)
      .steps;
}

}  // namespace

TEST(Detections, DefaultsReportEveryVisibleLandmarkWithTheNoiseOfKnownIds) {
  Step step = steps_of(sensor("detections"), 1)[0];
  Step known = steps_of(sensor("landmarks"), 1)[0];
  ASSERT_TRUE(step.has_detections);
  ASSERT_FALSE(step.has_obs);
  ASSERT_FALSE(known.has_detections);
  ASSERT_EQ(step.detections.size(), 3u);
  std::map<int, slam::core::Detection> by_id;
  for (size_t k = 0; k < 3; ++k) by_id[step.detection_ids[k]] = step.detections[k];
  for (const auto& o : known.obs) {
    ASSERT_TRUE(by_id.count(o.id));
    EXPECT_EQ(by_id[o.id].bearing, o.bearing);
    EXPECT_EQ(by_id[o.id].range, o.range);
  }
}

TEST(Detections, EmpiricalMissAndFalseRates) {
  SensorConfig s = sensor("detections");
  s.p_detect = 0.8;
  s.false_rate = 1.5;
  std::vector<Step> steps = steps_of(s, 4000);
  double n_true = 0, n_false = 0, first_is_zero = 0, sum_range = 0;
  for (const Step& step : steps) {
    for (size_t k = 0; k < step.detections.size(); ++k) {
      if (step.detection_ids[k] >= 0) {
        ++n_true;
        continue;
      }
      ++n_false;
      sum_range += step.detections[k].range;
      EXPECT_GE(step.detections[k].bearing, -kPi);
      EXPECT_LT(step.detections[k].bearing, kPi);
    }
    if (!step.detection_ids.empty() && step.detection_ids[0] == 0) ++first_is_zero;
  }
  double n = static_cast<double>(steps.size());
  EXPECT_NEAR(n_true / (3 * n), 0.8, 0.015);
  EXPECT_NEAR(n_false / n, 1.5, 0.08);
  EXPECT_NEAR(sum_range / n_false, 10.0, 0.35);
  // Each of the 0.8 * 3 + 1.5 expected entries is equally likely to come first.
  EXPECT_NEAR(first_is_zero / n, 0.8 / 3.9, 0.04);
}
