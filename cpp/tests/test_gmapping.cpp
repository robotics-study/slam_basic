// gmapping, the mirror of python/tests/test_gmapping.py: the same contracts and the same pinned
// doubles.

#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/metrics.hpp"
#include "slam/filter_based/gmapping.hpp"
#include "slam/filtering/grid_mapping.hpp"
#include "test_util.hpp"

using namespace slam::core;
using slam::filter_based::GMapping;
using slam::filter_based::ScanLikelihood;
using slam::filter_based::TileMap;

namespace {

class Probe final : public GMapping {
 public:
  using GMapping::GMapping;
  using GMapping::climb;
  using GMapping::draw;
  using GMapping::log_motion;
  Rng& rng() { return rng_; }
};

ParamSet params(const std::string& section = "filter_based", const std::string& algo = "gmapping") {
  return ParamSet::from_yaml(slam::test::repo_path("configs/" + section + "/" + algo + ".yaml"));
}

// The episode points into the grid of the scenario, so the scenario outlives it.
const slam::maps::Scenario& loop() {
  static const auto sc =
      slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/loop01_scan_ring.yaml"));
  return sc;
}

Episode episode(double noise = 1.0) {
  auto sc = loop();
  sc.sigma_xy *= noise;
  sc.sigma_theta *= noise;
  Episode ep = demo::episode_of(sc);
  ep.grid = &loop().grid;
  return ep;
}

const slam::maps::OccupancyGrid2D& wall_grid() {
  static const auto grid = slam::test::make_grid(std::vector<std::string>(6, std::string(10, '.')));
  return grid;
}

// End points on a straight wall at y = 2.02 seen from (4, 1), one per half cell.
std::vector<Point> wall_scan(int first, int last) {
  std::vector<Point> scan;
  for (int k = first; k < last; ++k) scan.push_back(Point{(1.25 + 0.5 * k) - 4.0, 2.02 - 1.0});
  return scan;
}

TileMap wall_map() {
  return TileMap(wall_grid()).updated(Pose{4.0, 1.0, 0.0}, wall_scan(0, 12), 2.0);
}

}  // namespace

TEST(GMapping, ParamsComeFromTheYaml) {
  ParamSet p = params();
  EXPECT_EQ(p.scenarios(), std::vector<std::string>{"loop01_scan_ring"});
  EXPECT_EQ(p.get_int("n_particles"), 10);
  EXPECT_THROW(p.set("n_particles", 0), std::runtime_error);
  EXPECT_THROW(p.set("p_hit", 0.4), std::runtime_error);
}

TEST(GMapping, TileMapEqualsTheDenseMapOfGridMapping) {
  Episode ep = episode(0.0);
  ep.steps.resize(6);
  ParamSet p = params("filtering", "grid_mapping");
  p.set("x0", ep.steps[0].gt.x);
  p.set("y0", ep.steps[0].gt.y);
  p.set("theta_deg", 90.0);
  slam::filtering::GridMapping dense(p);
  const EstimateResult result = dense.run(ep, nullptr);
  const TileMap empty(*ep.grid);
  TileMap tiles = empty;
  for (size_t t = 0; t < ep.steps.size(); ++t) {
    tiles = tiles.updated(result.poses[t], ep.steps[t].scan, std::log(0.9 / (1.0 - 0.9)));
  }
  std::vector<double> field(result.grid.log_odds.size(), 0.0);
  for (const CellProb& c : tiles.changes(empty)) {
    field[static_cast<size_t>(c.row * ep.grid->width() + c.col)] = c.p;
  }
  EXPECT_EQ(field, result.grid.log_odds);
}

TEST(GMapping, UpdatingAMapLeavesTheOldOneAndSharesTheRest) {
  const auto grid = slam::test::make_grid(std::vector<std::string>(8, std::string(32, '.')));
  const TileMap before = TileMap(grid).updated(Pose{1.5, 1.5, 0.0}, {Point{25.0, 0.0}}, 1.0);
  const TileMap after = before.updated(Pose{1.5, 1.5, 0.0}, {Point{3.0, 0.0}}, 1.0);
  EXPECT_NE(after.tiles()[0], before.tiles()[0]);
  for (size_t t = 1; t < 4; ++t) EXPECT_EQ(after.tiles()[t], before.tiles()[t]);
  EXPECT_EQ(after.changes(before).size(), 4u);
}

TEST(GMapping, LikelihoodIsFlatAlongAWallAndQuadraticAcrossIt) {
  const TileMap map = wall_map();
  const std::vector<Point> scan = wall_scan(3, 9);
  ScanLikelihood likelihood(map, scan, 0.1);
  for (const double slide : {-0.4, 0.0, 0.2, 0.7}) {
    EXPECT_NEAR(likelihood.at(Pose{4.0 + slide, 1.0, 0.0}).first, 0.0, 1e-20);
  }
  EXPECT_NEAR(likelihood.at(Pose{4.0, 1.05, 0.0}).first, -6 * 0.05 * 0.05 / (2 * 0.1 * 0.1), 1e-12);
  const auto [far, matched] = likelihood.at(Pose{4.0, -20.0, 0.0});
  EXPECT_NEAR(far, -6 / (2 * 0.1 * 0.1), 1e-9);
  EXPECT_EQ(matched, 0);
}

TEST(GMapping, SingleOccupiedCellIsAPoint) {
  const std::vector<Point> scan{Point{2.0, 0.0}};
  const TileMap map = TileMap(wall_grid()).updated(Pose{1.0, 2.5, 0.0}, scan, 2.0);
  ScanLikelihood likelihood(map, scan, 0.5);
  EXPECT_NEAR(likelihood.at(Pose{1.3, 2.9, 0.0}).first, -0.25 / (2 * 0.25), 1e-12);
  EXPECT_FALSE(map.surface(-1, 0).has_value());
}

TEST(GMapping, WeightFactorIsTheSumOverTheLattice) {
  const TileMap map = wall_map();
  const std::vector<Point> scan = wall_scan(0, 12);
  Probe est(params());
  ScanLikelihood likelihood(map, scan, 0.1);
  const Pose before{3.52, 0.97, 0.01};
  const Twist u{0.5, 0.02, 0.0};
  const Pose mode = est.climb(before, u, likelihood).first;
  double expected = 0.0;
  for (int i = -2; i <= 2; ++i) {
    for (int j = -2; j <= 2; ++j) {
      for (int k = -2; k <= 2; ++k) {
        const Pose pose = pose_compose(mode, Twist{0.03 * i, 0.03 * j, 0.005 * k});
        expected += std::exp(likelihood.at(pose).first + est.log_motion(before, u, pose));
      }
    }
  }
  const double factor = est.draw(before, u, likelihood, {0.3, -1.0, 0.5}).second;
  const double tau = 2.0 * std::acos(-1.0);
  const double cell = 0.03 * 0.03 * 0.005 / (std::pow(tau, 1.5) * 0.05 * 0.05 * 0.035);
  EXPECT_NEAR(factor, std::log(expected * cell), 1e-9);
  EXPECT_EQ(est.draw(before, u, likelihood, {2.0, 1.0, -1.0}).second, factor);
}

TEST(GMapping, AScanThatMissesTheMapFallsBackToTheMotionModel) {
  const TileMap map = wall_map();
  const std::vector<Point> scan{Point{0.0, -0.5}, Point{0.4, -0.5}};
  Probe est(params());
  ScanLikelihood away(map, scan, 0.1);
  const auto [pose, factor] =
      est.draw(Pose{3.5, 1.0, 0.0}, Twist{0.5, 0.0, 0.0}, away, {1.0, -2.0, 1.0});
  EXPECT_EQ(pose.x, 4.05);
  EXPECT_EQ(pose.y, 0.9);
  EXPECT_EQ(factor, away.at(pose).first);
}

TEST(GMapping, WithoutOdometryNoiseTheErrorIsBelowHalfACell) {
  const Episode ep = episode(0.0);
  ParamSet p = params();
  p.set("n_particles", 2);
  p.set("sigma_xy", 0.001);
  p.set("sigma_theta", 0.001);
  EXPECT_LT(evaluate(GMapping(p).run(ep, nullptr), ep)["ate_rmse"], 0.125);
}

TEST(GMapping, LoopIsPinnedToThePythonValues) {
  const Episode ep = episode();
  ParamSet p = params();
  p.set("n_particles", 5);
  GMapping est(p);
  std::ostringstream out;
  TraceRecorder recorder(out);
  auto metrics = evaluate(est.run(ep, &recorder), ep);
  EXPECT_EQ(metrics["ate_rmse"], 0.13412528179990035);
  EXPECT_EQ(metrics["map_iou"], 0.3277777777777778);
  EXPECT_EQ(metrics["rpe_rmse"], 0.061358091303007976);
  const auto [referenced, stored] = est.tile_counts();
  EXPECT_LT(stored, 0.6 * referenced);
  EXPECT_NE(out.str().find("\"ancestors\""), std::string::npos);

  p.set("improved_proposal", false);
  EXPECT_LT(evaluate(GMapping(p).run(ep, nullptr), ep)["ate_rmse"], 2.0);
}
