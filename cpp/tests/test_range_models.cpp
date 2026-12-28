// foundations/range_models tests - the C++ mirror of python/tests/test_range_models.py: a
// mixture that integrates to one, EM that never lowers the likelihood, an exact distance
// transform, the likelihoods of a scan over poses and the same pinned doubles.

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/foundations/range_models.hpp"
#include "slam/maps/occupancy_grid.hpp"

namespace {

using namespace slam::core;
using namespace slam::foundations;
using slam::maps::OccupancyGrid2D;

const BeamModel kModel{0.8, 0.1, 0.05, 0.05, 0.3, 0.5, 6.5};
const FieldModel kField{0.9, 0.1, 0.2, 6.5};
const Pose kPose{1.6, 1.3, 0.2};
const Pose kNear{1.7, 1.2, 0.25};

// 5 x 4 m with walls all around and one block.
OccupancyGrid2D room() {
  const int h = 16;
  const int w = 20;
  std::vector<std::uint16_t> pixels(h * w, 255);
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      const bool wall = r == 0 || r == h - 1 || c == 0 || c == w - 1;
      const bool block = r >= 5 && r < 8 && c >= 11 && c < 14;
      if (wall || block) pixels[r * w + c] = 0;
    }
  }
  return {pixels, h, w, 0.25, {0.0, 0.0}};
}

Scan clean_scan(const OccupancyGrid2D& grid) {
  Scan scan;
  for (int k = 0; k < 24; ++k) {
    const double b = -kPi + k * kPi / 12.0;
    scan.push_back({b, expected_range(grid, kPose, b, kModel.r_max)});
  }
  return scan;
}

std::vector<Reading> readings(int n) {
  Rng rng(3);
  std::vector<Reading> out(n);
  for (Reading& r : out) r.expected = 1.5 + 3.5 * rng.uniform01();
  for (Reading& r : out) r.range = sample_range(r.expected, kModel, rng);
  return out;
}

const BeamModel kStart{0.25, 0.25, 0.25, 0.25, 1.0, 1.0, 6.5};

TEST(RangeModels, TheMixtureIntegratesToOne) {
  for (double expected : {4.0, 6.4, 6.5, 0.2}) {
    const int n = 40000;
    const double step = kModel.r_max / n;
    double density = 0.0;
    for (int i = 0; i < n; ++i) density += beam_density((i + 0.5) * step, expected, kModel) * step;
    EXPECT_NEAR(density, 1.0 - kModel.maximum, 5e-5);
    EXPECT_EQ(beam_density(kModel.r_max, expected, kModel), kModel.maximum);
  }
}

TEST(RangeModels, EmRaisesTheLikelihoodAndRecoversTheParameters) {
  const std::vector<Fit> history = fit_beam_model(readings(2000), kStart, 30);
  ASSERT_EQ(history.size(), 31u);
  for (std::size_t k = 1; k < history.size(); ++k) {
    EXPECT_GE(history[k].log_likelihood, history[k - 1].log_likelihood - 1e-6);
  }
  const BeamModel found = history.back().model;
  EXPECT_NEAR(found.hit, 0.8, 0.03);
  EXPECT_NEAR(found.maximum, 0.05, 0.015);
  EXPECT_NEAR(found.sigma, 0.3, 0.02);
  EXPECT_NEAR(found.rate, 0.5, 0.35);
}

TEST(RangeModels, EmLeavesUnusedComponentsAloneAndRejectsExcludedReadings) {
  const BeamModel only_max{0.0, 0.0, 0.5, 0.5, 0.3, 0.5, 6.5};
  const BeamModel found = fit_beam_model({{6.5, 4.0}, {6.5, 3.0}}, only_max, 1).back().model;
  EXPECT_EQ(found.maximum, 1.0);
  EXPECT_EQ(found.sigma, 0.3);
  EXPECT_EQ(found.rate, 0.5);
  const BeamModel no_max{0.85, 0.1, 0.0, 0.05, 0.3, 0.5, 6.5};
  EXPECT_THROW(fit_beam_model({{6.5, 4.0}}, no_max, 1), std::invalid_argument);
}

TEST(RangeModels, TheDistanceFieldMatchesABruteForceSearch) {
  const OccupancyGrid2D grid = room();
  const DistanceField field = distance_field(grid);
  for (int r = 0; r < grid.height(); ++r) {
    for (int c = 0; c < grid.width(); ++c) {
      int nearest = std::numeric_limits<int>::max();
      for (int a = 0; a < grid.height(); ++a) {
        for (int b = 0; b < grid.width(); ++b) {
          if (grid.occupied(a, b)) nearest = std::min(nearest, (r - a) * (r - a) + (c - b) * (c - b));
        }
      }
      EXPECT_EQ(field[r][c], 0.25 * std::sqrt(nearest));
    }
  }
  const OccupancyGrid2D empty(std::vector<std::uint16_t>(12, 255), 3, 4, 0.25, {0.0, 0.0});
  EXPECT_TRUE(std::isinf(distance_field(empty)[1][2]));
  EXPECT_NEAR(distance_at(grid, field, 0.65, 1.4), 0.4, 1e-12);
  EXPECT_NEAR(distance_at(grid, field, 0.25, 1.4), 0.0, 1e-12);
}

TEST(RangeModels, BeamsWithoutAnEcho) {
  const OccupancyGrid2D grid = room();
  const Pose pose{1.5, 2.4, 0.0};
  const Scan silent{{0.0, kModel.r_max}};
  EXPECT_EQ(field_log_likelihood(grid, distance_field(grid), pose, silent, kField), 0.0);
  EXPECT_EQ(beam_log_likelihood(grid, pose, silent, kModel), std::log(kModel.maximum));
  EXPECT_EQ(scan_correlation(grid, pose, silent, kModel.r_max), 0.0);
}

TEST(RangeModels, PinnedValues) {
  const OccupancyGrid2D grid = room();
  const Scan scan = clean_scan(grid);
  EXPECT_EQ(beam_density(2.0, 4.0, kModel), 0.028965261135914737);
  EXPECT_EQ(beam_log_likelihood(grid, kNear, scan, kModel), 0.42764898813512653);
  EXPECT_EQ(field_log_likelihood(grid, distance_field(grid), kNear, scan, kField), 13.10559194959874);
  EXPECT_EQ(scan_correlation(grid, kNear, scan, kModel.r_max), 0.8759760567578591);
}

TEST(RangeModels, PinnedEm) {
  const Fit fit = fit_beam_model(readings(50), kStart, 5).back();
  EXPECT_EQ(fit.log_likelihood, -45.94556751258542);
  EXPECT_EQ(fit.model.sigma, 0.33340152902089903);
  EXPECT_EQ(fit.model.rate, 0.34780857794621467);
  EXPECT_EQ(fit.model.hit, 0.7956749621017181);
}

}  // namespace
