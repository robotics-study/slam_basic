// The 3D world and the LiDAR in it — the C++ mirror of python/tests/test_world.py and
// test_lidar.py.

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/estimator.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/world.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using namespace slam::core;

namespace {

const Plane kFloor{{0.0, 0.0, 1.0}, 0.0};
const Box3 kBox{{2.0, -1.0, 0.0}, {3.0, 1.0, 1.0}};
const Pole kPole{4.0, 0.0, 0.5, 0.0, 2.0};

// A room of 10 x 8 x 3 m around the origin, and a sensor standing in its middle.
const WorldConfig kRoom{{kFloor,
                         {{0.0, 0.0, 1.0}, 3.0},
                         {{1.0, 0.0, 0.0}, 5.0},
                         {{1.0, 0.0, 0.0}, -5.0},
                         {{0.0, 1.0, 0.0}, 4.0},
                         {{0.0, 1.0, 0.0}, -4.0}},
                        {},
                        {}};
const SplineConfig kStill{0.1, 1.0, std::vector<Vec6>(5, {0.0, 0.0, 1.0, 0.0, 0.0, 0.0})};
const LidarConfig kFlat{1, 4, {0.0, 0.0}, 0.5, 20.0, 0.0, 0.001, {}, 1};

double cast(const WorldConfig& world, const Vec3& o, const Vec3& d) {
  double norm = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
  return World(world).cast(o, {d[0] / norm, d[1] / norm, d[2] / norm});
}

std::vector<int> scan(const LidarConfig& config, int t = 1, const SplineConfig& motion = kStill,
                      const WorldConfig& surfaces = kRoom) {
  World world(surfaces);
  Spline spline(motion);
  return *LidarSimulator(config, world, spline, 3).at(t);
}

slam::maps::Scenario scenario(const std::string& name) {
  return slam::maps::load_scenario(slam::test::repo_path("maps/scenarios/" + name + ".yaml"));
}

double surface_distance(const WorldConfig& world, const Vec3& p) {
  double nearest = INFINITY;
  for (const Plane& s : world.planes) {
    double along = s.normal[0] * p[0] + s.normal[1] * p[1] + s.normal[2] * p[2];
    nearest = std::min(nearest, std::abs(along - s.offset));
  }
  for (const Pole& s : world.poles) {
    nearest = std::min(nearest, std::abs(std::hypot(p[0] - s.x, p[1] - s.y) - s.radius));
  }
  for (const Box3& s : world.boxes) {
    double outside = 0.0, inside = -INFINITY;
    for (size_t k = 0; k < 3; ++k) {
      double out = std::max(s.low[k] - p[k], p[k] - s.high[k]);
      outside += std::max(out, 0.0) * std::max(out, 0.0);
      inside = std::max(inside, out);
    }
    nearest = std::min(nearest, outside > 0.0 ? std::sqrt(outside) : -inside);
  }
  return nearest;
}

}  // namespace

TEST(World, PlaneRanges) {
  for (double scale : {1.0, -4.0}) {
    WorldConfig floor{{{{0.0, 0.0, scale}, 0.0}}, {}, {}};
    EXPECT_DOUBLE_EQ(cast(floor, {0.0, 0.0, 1.0}, {3.0, 0.0, -4.0}), 1.25);
    EXPECT_EQ(cast(floor, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}), INFINITY);  // parallel
    EXPECT_EQ(cast(floor, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), INFINITY);  // inside the plane
    EXPECT_EQ(cast(floor, {0.0, 0.0, 1.0}, {0.0, 0.0, 1.0}), INFINITY);  // behind
  }
}

TEST(World, BoxRanges) {
  WorldConfig box{{}, {kBox}, {}};
  EXPECT_DOUBLE_EQ(cast(box, {0.0, 0.0, 0.5}, {1.0, 0.0, 0.0}), 2.0);
  EXPECT_DOUBLE_EQ(cast(box, {2.5, 0.0, 3.0}, {0.0, 0.0, -1.0}), 2.0);
  EXPECT_DOUBLE_EQ(cast(box, {0.0, 0.0, 1.5}, {4.0, 0.0, -1.0}), std::sqrt(17.0) / 2.0);
  EXPECT_DOUBLE_EQ(cast(box, {0.0, 1.0, 0.5}, {1.0, 0.0, 0.0}), 2.0);     // along the closed face
  EXPECT_EQ(cast(box, {0.0, 0.0, 0.5}, {0.0, 1.0, 0.0}), INFINITY);       // outside the slab
  EXPECT_EQ(cast(box, {0.0, 0.0, 1.5}, {1.0, 0.0, 0.0}), INFINITY);       // over it
  EXPECT_EQ(cast(box, {0.0, 0.0, 0.5}, {1.0, 1.0, 0.0}), INFINITY);       // past it
  EXPECT_FALSE(cast(box, {2.5, 0.0, 0.5}, {1.0, 0.0, 0.0}) < INFINITY);   // from inside
}

TEST(World, PoleRangesAndTheNearestSurface) {
  WorldConfig pole{{}, {}, {kPole}};
  EXPECT_DOUBLE_EQ(cast(pole, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}), 3.5);
  EXPECT_DOUBLE_EQ(cast(pole, {0.0, 0.3, 1.0}, {1.0, 0.0, 0.0}), 3.6);
  EXPECT_DOUBLE_EQ(cast(pole, {0.0, 0.0, 1.0}, {7.0, 0.0, 1.0}), std::sqrt(50.0) / 2.0);
  EXPECT_EQ(cast(pole, {0.0, 0.6, 1.0}, {1.0, 0.0, 0.0}), INFINITY);
  EXPECT_EQ(cast(pole, {0.0, 0.0, 1.0}, {3.0, 0.0, 1.0}), INFINITY);   // above the top
  EXPECT_EQ(cast(pole, {4.0, 0.0, 5.0}, {0.0, 0.0, -1.0}), INFINITY);  // along the axis
  WorldConfig all{{{{1.0, 0.0, 0.0}, 6.0}}, {kBox}, {kPole}};
  EXPECT_EQ(cast(all, {0.0, 0.0, 0.5}, {1.0, 0.0, 0.0}), 2.0);
  EXPECT_EQ(cast(all, {0.0, 0.0, 1.5}, {1.0, 0.0, 0.0}), 3.5);
  EXPECT_EQ(cast(all, {0.0, 0.0, 2.5}, {1.0, 0.0, 0.0}), 6.0);
  World world(all);
  EXPECT_TRUE(world.blocked({0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}));
  EXPECT_FALSE(world.blocked({0.0, 0.0, 0.5}, {1.9, 0.0, 0.5}));
}

TEST(Lidar, FiringPattern) {
  EXPECT_EQ(scan(kFlat), (std::vector<int>{5000, 4000, 5000, 4000}));
  LidarConfig turned = kFlat;
  turned.mount = {1.0, 0.0, 0.0, 0.0, 0.0, 90.0};
  EXPECT_EQ(scan(turned), (std::vector<int>{4000, 4000, 4000, 6000}));
  LidarConfig config = kFlat;
  config.rings = 3;
  config.elevation_deg = {-30.0, 30.0};
  config.every = 2;
  std::vector<int> image = scan(config, 2);
  EXPECT_EQ(std::vector<int>(image.begin(), image.begin() + 3), (std::vector<int>{2000, 5000, 4000}));
  std::vector<LidarPoint> cloud = Lidar(config, 0.1).decode(image);
  ASSERT_EQ(cloud.size(), 12u);
  EXPECT_NEAR(cloud[8].point[0], 2.0 * std::sqrt(3.0), 1e-3);
  EXPECT_NEAR(cloud[8].point[2], 2.0, 1e-3);
  EXPECT_EQ(cloud[8].ring, 2);
  EXPECT_NEAR(cloud[0].offset, -0.15, 1e-12);
  EXPECT_EQ(cloud[11].offset, 0.0);  // the sweep ends at the step
}

TEST(Lidar, SweepsAndLimits) {
  LidarConfig config = kFlat;
  config.every = 2;
  World world(kRoom);
  Spline spline(kStill);
  LidarSimulator simulator(config, world, spline, 3);
  for (int t = 0; t < 5; ++t) EXPECT_EQ(simulator.at(t).has_value(), t == 2 || t == 4) << t;
  config = kFlat;
  config.range_max = 4.5;
  EXPECT_EQ(scan(config), (std::vector<int>{0, 4000, 0, 4000}));
  config = kFlat;
  config.range_min = 4.5;
  EXPECT_EQ(scan(config), (std::vector<int>{5000, 0, 5000, 0}));
  config = kFlat;
  config.columns = 500;
  config.sigma_range = 9.0;
  std::vector<int> noisy = scan(config);
  EXPECT_EQ(*std::min_element(noisy.begin(), noisy.end()), 0);
}

TEST(Lidar, NoiseHasTheDeclaredSigmaAndIgnoresTheLimits) {
  LidarConfig config = kFlat;
  config.columns = 4000;
  config.resolution = 1e-6;
  std::vector<int> exact = scan(config);
  config.sigma_range = 0.02;
  std::vector<int> noisy = scan(config);
  config.range_max = 4.5;
  std::vector<int> limited = scan(config);
  double sum = 0.0;
  for (size_t k = 0; k < exact.size(); ++k) {
    double error = (noisy[k] - exact[k]) * 1e-6;
    sum += error * error / static_cast<double>(exact.size());
    if (limited[k] != 0) {
      EXPECT_EQ(limited[k], noisy[k]);
    }
  }
  EXPECT_NEAR(std::sqrt(sum), 0.02, 0.0006);
}

TEST(Lidar, DeskewingPutsThePointsBackOnTheSurfaces) {
  slam::maps::Scenario sc = scenario("hall01_lidar_loop");
  LidarConfig config = *sc.lidar;
  config.sigma_range = 0.0;
  Spline spline(*sc.spline);
  Lidar lidar(config, spline.tick());
  int fastest = 1;
  auto turn = [&](int t) { return std::abs(spline.state(spline.stamp(t)).angular_rate[2]); };
  for (int t = 1; t < spline.steps(); ++t) {
    if (turn(t) > turn(fastest)) fastest = t;
  }
  double stamp = spline.stamp(fastest), worst = 0.0;
  int distorted = 0;
  std::vector<LidarPoint> cloud = lidar.decode(scan(config, fastest, *sc.spline, *sc.world));
  for (const LidarPoint& p : cloud) {
    Pose3 at_firing = compose(spline.pose(stamp + p.offset), lidar.mount());
    Pose3 at_stamp = compose(spline.pose(stamp), lidar.mount());
    worst = std::max(worst, surface_distance(*sc.world, act(at_firing, p.point)));
    distorted += surface_distance(*sc.world, act(at_stamp, p.point)) > 0.1;
  }
  EXPECT_LE(worst, config.resolution / 2 + 1e-9);
  EXPECT_GT(distorted, static_cast<int>(cloud.size()) * 3 / 10);
}

TEST(Lidar, IsAnExtraInputThatNeedsASplineAndAWorld) {
  slam::maps::Scenario sc = scenario("corridor04_lidar_degenerate");
  std::set<Capability> provided =
      provided_capabilities(sc.sensor, nullptr, nullptr, &*sc.imu, &*sc.lidar);
  EXPECT_NO_THROW(check_capabilities("lio", {Capability::IMU, Capability::LIDAR}, provided));
  EXPECT_EQ(capability_from(to_string(Capability::LIDAR)), Capability::LIDAR);
  Episode ep = build_episode(sc.grid, {}, INFINITY, sc.sensor, &sc.landmarks, 0.0, 0.0, 1, nullptr,
                             nullptr, nullptr, nullptr, &kStill, nullptr, &kRoom, &kFlat);
  EXPECT_EQ(ep.lidar->columns, 4);
  EXPECT_EQ(*ep.tick, 0.1);
  EXPECT_FALSE(ep.steps[0].cloud.has_value());
  EXPECT_EQ(*ep.steps[1].cloud, (std::vector<int>{5000, 4000, 5000, 4000}));
  EXPECT_THROW(build_episode(sc.grid, {}, INFINITY, sc.sensor, &sc.landmarks, 0.0, 0.0, 1, nullptr,
                             nullptr, nullptr, nullptr, &kStill, nullptr, nullptr, &kFlat),
               std::runtime_error);
}

TEST(Lidar, ACameraLooksPastALowBoxOfTheWorld) {
  slam::maps::Scenario sc = scenario("hall01_lidar_loop");
  CameraConfig camera;
  camera.width = 640, camera.height = 480;
  camera.fx = camera.fy = 300.0, camera.cx = 320.0, camera.cy = 240.0;
  camera.depth_min = 0.1, camera.depth_max = 20.0;
  PointsConfig points;
  points.listed = {{8.0, 2.0, 0.5}, {8.0, 2.0, 2.5}};
  std::vector<Vec6> place{{3.0, 2.0, 1.0, 0.0, 0.0, 0.0}};
  WorldConfig low{{}, {{{5.0, 1.0, 0.0}, {6.0, 3.0, 1.0}}}, {}};
  auto seen = [&](const WorldConfig* world) {
    return build_episode(sc.grid, {}, INFINITY, sc.sensor, &sc.landmarks, 0.0, 0.0, 1, nullptr,
                         &camera, &points, &place, nullptr, nullptr, world)
        .steps[0]
        .feature_ids;
  };
  EXPECT_EQ(seen(nullptr), (std::vector<int>{0, 1}));  // the grid is free here
  EXPECT_EQ(seen(&low), (std::vector<int>{1}));
}
