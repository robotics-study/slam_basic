// Scenario / map loaders against the real repo yaml files — the C++ mirror of
// python/tests/test_loader.py.

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/sim.hpp"
#include "slam/core/trajectory.hpp"
#include "slam/maps/loader.hpp"
#include "test_util.hpp"

using slam::maps::load_map;
using slam::maps::load_scenario;
using slam::maps::OccupancyGrid2D;
using slam::maps::Scenario;

namespace {

// The poses at the steps in which a sensor with this `every` measures.
std::vector<slam::core::Pose> spline_poses(const slam::core::SplineConfig& config, int every) {
  slam::core::Spline spline(config);
  std::vector<slam::core::Pose> poses;
  for (int t = 0; t < spline.steps(); t += every) {
    poses.push_back(spline.planar_pose(spline.stamp(t)));
  }
  return poses;
}

}  // namespace

TEST(Loader, LoadsRealGrid) {
  OccupancyGrid2D g = load_map(slam::test::repo_path("maps/grid/corridor01.yaml"));
  EXPECT_EQ(g.height(), 7);
  EXPECT_EQ(g.width(), 25);
  EXPECT_DOUBLE_EQ(g.resolution(), 0.5);
  EXPECT_DOUBLE_EQ(g.origin()[0], 0.0);
  EXPECT_DOUBLE_EQ(g.origin()[1], 0.0);
  // Border walls are occupied, corridor center is free.
  ASSERT_TRUE(g.occupied(0, 0));
  ASSERT_FALSE(g.occupied(3, 1));
}

TEST(Loader, LoadsBeamScenario) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/corridor01_back_and_forth.yaml"));
  EXPECT_EQ(sc.sensor.type, "beam");
  ASSERT_TRUE(sc.sensor.has_beams);
  EXPECT_EQ(sc.sensor.beams, 361);
  ASSERT_TRUE(sc.sensor.has_fov_deg);
  EXPECT_DOUBLE_EQ(sc.sensor.fov_deg, 360.0);
  ASSERT_FALSE(sc.sensor.has_sigma_bearing);
  ASSERT_FALSE(sc.has_landmarks);
  // Lattice-matched odometry: sub-quantum position noise, ZERO heading noise (the
  // histogram lattice cannot represent a rotation finer than its own bin).
  EXPECT_DOUBLE_EQ(sc.sigma_xy, 0.05);
  EXPECT_DOUBLE_EQ(sc.sigma_theta, 0.0);
  EXPECT_DOUBLE_EQ(sc.step_meters, 0.5);
  EXPECT_EQ(sc.seed, 42);
  EXPECT_EQ(sc.waypoints.size(), 3u);
}

TEST(Loader, LoadsLandmarksScenario) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/office01_landmarks.yaml"));
  EXPECT_EQ(sc.sensor.type, "landmarks");
  ASSERT_FALSE(sc.sensor.has_beams);
  ASSERT_FALSE(sc.sensor.has_fov_deg);
  ASSERT_TRUE(sc.sensor.has_sigma_bearing);
  EXPECT_DOUBLE_EQ(sc.sensor.sigma_bearing, 0.03);
  ASSERT_TRUE(sc.has_landmarks);
  EXPECT_EQ(sc.landmarks.size(), 10u);
}

TEST(Loader, MapPathResolvesAbsolute) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/corridor01_back_and_forth.yaml"));
  std::filesystem::path expected =
      std::filesystem::weakly_canonical(slam::test::repo_path("maps/grid/corridor01.yaml"));
  EXPECT_EQ(std::filesystem::path(sc.map_path), expected);
}

TEST(Loader, EveryScenarioLandmarkIsObservedAlongThePath) {
  // A landmark placed inside an occupied cell loads fine but is never visible.
  int checked = 0;
  for (const auto& entry :
       std::filesystem::directory_iterator(slam::test::repo_path("maps/scenarios"))) {
    if (entry.path().extension() != ".yaml") continue;
    Scenario sc = load_scenario(entry.path().string());
    if (!sc.has_landmarks || sc.sensor.type != "landmarks") continue;
    auto poses = sc.spline ? spline_poses(*sc.spline, sc.sensor.every)
                           : slam::core::resample(sc.waypoints, sc.step_meters);
    for (const auto& lm : sc.landmarks) {
      EXPECT_TRUE(std::any_of(poses.begin(), poses.end(), [&](const auto& p) {
        return std::hypot(lm.x - p.x, lm.y - p.y) <= sc.sensor.range_max &&
               slam::core::landmark_visible(sc.grid, slam::core::Point{p.x, p.y}, lm);
      })) << entry.path().filename() << ": landmark (" << lm.x << ", " << lm.y
          << ") is never visible";
    }
    ++checked;
  }
  EXPECT_GE(checked, 2);
}

TEST(Loader, LoadsDetectionsAndLoopClosures) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/loop01_ambiguous_places.yaml"));
  EXPECT_EQ(sc.sensor.type, "detections");
  EXPECT_DOUBLE_EQ(sc.sensor.p_detect, 0.95);
  EXPECT_DOUBLE_EQ(sc.sensor.false_rate, 0.3);
  ASSERT_TRUE(sc.has_loops);
  EXPECT_DOUBLE_EQ(sc.loops.radius, 0.75);
  EXPECT_EQ(sc.loops.min_gap, 20);
  EXPECT_DOUBLE_EQ(sc.loops.p_false, 0.0);  // declared default
  ASSERT_EQ(sc.loops.aliases.size(), 1u);
  EXPECT_EQ(sc.loops.aliases[0].a.theta, slam::core::kPi / 2);
  EXPECT_EQ(sc.loops.aliases[0].b.theta, -slam::core::kPi / 2);
  EXPECT_DOUBLE_EQ(sc.loops.aliases[0].p, 0.6);
}

TEST(Loader, RejectsInvalidDetectionAndLoopSettings) {
  // Every case breaks one setting of a scenario that loads.
  auto scenario = [](const std::string& sensor, const std::string& loops) {
    return slam::test::write_temp(
        "bad.yaml", "map: " + slam::test::repo_path("maps/grid/loop01.yaml") +
                        "\npath: [[1.875, 1.375], [1.875, 7.625]]\nstep_meters: 0.5\nsensor: {" +
                        sensor + ", range_max: 6.0, sigma_range: 0.05}\n" +
                        "landmarks: [[3.375, 6.625]]\nodom_noise: {sigma_xy: 0, sigma_theta: 0}\n" +
                        "loop_closures: {" + loops + "}\nseed: 1\n");
  };
  const std::string good_sensor = "type: detections, sigma_bearing: 0.03, p_detect: 0.9";
  const std::string good_loops = "radius: 0.5, min_gap: 5, sigma_xy: 0.1, sigma_theta: 0.1";
  EXPECT_NO_THROW(load_scenario(scenario(good_sensor, good_loops)));
  for (const std::string& sensor : {
           "type: sonar",
           "type: detections",  // no sigma_bearing
           "type: beam, p_detect: 0.9",
           "type: landmarks, false_rate: 1.0",
           "type: detections, sigma_bearing: 0.03, p_detect: 1.2",
           "type: detections, sigma_bearing: 0.03, false_rate: -0.1",
       }) {
    EXPECT_THROW(load_scenario(scenario(sensor, good_loops)), std::runtime_error) << sensor;
  }
  for (const std::string& loops : {
           "min_gap: 5, sigma_xy: 0.1, sigma_theta: 0.1",  // no radius
           "radius: 0, min_gap: 5, sigma_xy: 0.1, sigma_theta: 0.1",
           "radius: 0.5, min_gap: 0, sigma_xy: 0.1, sigma_theta: 0.1",
           "radius: 0.5, min_gap: 5, sigma_xy: -1, sigma_theta: 0.1",
           "radius: 0.5, min_gap: 5, sigma_xy: 0.1, sigma_theta: 0.1, p_false: 2",
           "radius: 0.5, min_gap: 5, sigma_xy: 0.1, sigma_theta: 0.1, "
           "aliases: [{a: [0, 0], b: [0, 0, 0], radius: 1}]",
       }) {
    EXPECT_THROW(load_scenario(scenario(good_sensor, loops)), std::runtime_error) << loops;
  }
}

TEST(Loader, LoadsCameraPointsAndListedPoses) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/room03_unmatched_views.yaml"));
  ASSERT_TRUE(sc.has_camera && sc.has_points && sc.has_poses3);
  EXPECT_EQ(sc.camera.width, 640);
  EXPECT_EQ(sc.camera.fx, 420.0);
  EXPECT_EQ(sc.camera.mount, (slam::core::Vec6{0.0, 0.0, 0.8, 0.0, 0.0, 0.0}));
  EXPECT_FALSE(sc.camera.ids_given || sc.camera.baseline.has_value());
  EXPECT_EQ(sc.camera.p_outlier, 0.0);  // declared default
  EXPECT_EQ(sc.camera.descriptor_flip, 0.05);
  EXPECT_EQ(sc.points.walls->count, 300);
  EXPECT_EQ(sc.points.box->low, (slam::core::Vec3{0.6, 3.6, 0.2}));
  EXPECT_EQ(sc.poses3.at(1), (slam::core::Vec6{2.8, 1.52, 0.03, 1.0, -2.0, 84.0}));
  EXPECT_EQ(sc.waypoints.at(1), (slam::core::Point{2.8, 1.52}));
}

TEST(Loader, RejectsInvalidCameraSettings) {
  auto scenario = [](const std::string& motion, const std::string& points,
                     const std::string& camera) {
    return slam::test::write_temp(
        "bad.yaml", "map: " + slam::test::repo_path("maps/grid/room03.yaml") + "\n" + motion +
                        "sensor: {type: landmarks, range_max: 5.0, sigma_range: 0.05, "
                        "sigma_bearing: 0.03}\nlandmarks: [[3.375, 2.625]]\n"
                        "odom_noise: {sigma_xy: 0, sigma_theta: 0}\n" +
                        points + camera + "seed: 1\n");
  };
  const std::string motion = "poses3: [[1.5, 1.5, 0, 0, 0, 90]]\n";
  const std::string points = "points: {list: [[1.0, 2.0, 0.5]]}\n";
  auto camera = [](const std::string& width, const std::string& more) {
    return "camera: {width: " + width + ", height: 480, fx: 420, fy: 420, cx: 320, cy: 240, " +
           "depth_min: 0.3, depth_max: 7.0, sigma_pixel: 1.0" + more + "}\n";
  };
  const std::string good = camera("640", "");
  EXPECT_NO_THROW(load_scenario(scenario(motion, points, good)));
  auto rejects = [&](const std::string& m, const std::string& p, const std::string& c) {
    EXPECT_THROW(load_scenario(scenario(m, p, c)), std::runtime_error) << m << p << c;
  };
  rejects(motion, points, camera("0", ""));
  for (const std::string& more :
       {", p_outlier: 1.5", ", baseline: 0", ", descriptor_flip: 0.6", ", ids: maybe",
        ", mount: [0, 0, 0]", ", false_rate: -1"}) {
    rejects(motion, points, camera("640", more));
  }
  for (const std::string& p :
       {"", "points: {list: [[1.0, 2.0]]}\n", "points: {list: []}\n",
        "points: {walls: {count: 0, z_min: 0, z_max: 1}}\n",
        "points: {walls: {count: 1, z_min: 2, z_max: 1}}\n",
        "points: {box: {count: 1, min: [0, 2, 0], max: [1, 1, 1]}}\n"}) {
    rejects(motion, p, good);
  }
  rejects("poses3: [[1.5, 1.5, 0]]\n", points, good);
  rejects(motion + "step_meters: 0.5\n", points, good);
}

TEST(Loader, LoadsSplineAndImu) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/room03_imu_walk.yaml"));
  ASSERT_TRUE(sc.spline.has_value() && sc.imu.has_value());
  EXPECT_EQ(sc.spline->tick, 0.1);
  EXPECT_EQ(sc.spline->control.size(), 63u);
  EXPECT_EQ(sc.waypoints.at(7).x, sc.spline->control.at(7)[0]);
  EXPECT_EQ(sc.imu->per_tick, 20);
  EXPECT_EQ(sc.imu->gravity, 9.81);  // declared default
  EXPECT_EQ(sc.imu->gyro_bias, (slam::core::Vec3{0.01, -0.008, 0.005}));
  EXPECT_EQ(sc.sensor.every, 10);
}

TEST(Loader, RejectsInvalidImuSettings) {
  auto scenario = [](const std::string& motion, const std::string& imu, const std::string& every) {
    return slam::test::write_temp(
        "bad.yaml", "map: " + slam::test::repo_path("maps/grid/room03.yaml") + "\n" + motion +
                        "sensor: {type: landmarks, range_max: 5.0, sigma_range: 0.05, "
                        "sigma_bearing: 0.03, every: " + every +
                        "}\nlandmarks: [[3.375, 2.625]]\n"
                        "odom_noise: {sigma_xy: 0, sigma_theta: 0}\n" + imu + "seed: 1\n");
  };
  const std::string p = "[1, 1, 0, 0, 0, 0]";
  const std::string control = "control: [" + p + ", " + p + ", " + p + ", " + p + "]";
  const std::string motion = "spline: {tick: 0.1, knot: 0.5, " + control + "}\n";
  auto imu = [](const std::string& per_tick, const std::string& more) {
    return "imu: {per_tick: " + per_tick +
           ", sigma_gyro: 0, sigma_accel: 0, sigma_gyro_walk: 0, sigma_accel_walk: 0" + more + "}\n";
  };
  EXPECT_NO_THROW(load_scenario(scenario(motion, imu("2", ", accel_bias: [1, 2, 3]"), "2")));
  auto rejects = [&](const std::string& m, const std::string& i, const std::string& every) {
    EXPECT_THROW(load_scenario(scenario(m, i, every)), std::runtime_error) << m << i << every;
  };
  rejects(motion, imu("2", ""), "0");
  rejects(motion, imu("2", ""), "1.5");
  rejects(motion, imu("0", ""), "1");
  rejects(motion, imu("2.5", ""), "1");
  rejects(motion, imu("2", ", gravity: -1"), "1");
  rejects(motion, imu("2", ", gyro_bias: [1, 2]"), "1");
  rejects("spline: {tick: 0, knot: 0.5, " + control + "}\n", imu("2", ""), "1");
  rejects("spline: {tick: 0.1, knot: 0.5, control: [" + p + "]}\n", imu("2", ""), "1");
  rejects("spline: {tick: 0.1, knot: 0.5}\n", imu("2", ""), "1");
  rejects(motion + "step_meters: 0.5\n", imu("2", ""), "1");
  rejects(motion + "poses3: [" + p + "]\n", imu("2", ""), "1");
  rejects("poses3: [" + p + "]\n", imu("2", ""), "1");  // an imu needs a spline
}

TEST(Loader, LoadsWorldAndLidar) {
  Scenario sc = load_scenario(slam::test::repo_path("maps/scenarios/hall01_lidar_loop.yaml"));
  ASSERT_TRUE(sc.world.has_value() && sc.lidar.has_value());
  EXPECT_EQ(sc.world->planes.size(), 6u);
  EXPECT_EQ(sc.world->planes.at(1).offset, 3.0);
  EXPECT_EQ(sc.world->boxes.at(0).high, (slam::core::Vec3{10.0, 7.5, 3.0}));
  EXPECT_EQ(sc.world->poles.at(0).radius, 0.1);
  EXPECT_EQ(sc.lidar->rings, 16);
  EXPECT_EQ(sc.lidar->columns, 180);
  EXPECT_EQ(sc.lidar->elevation_deg, (std::array<double, 2>{-15.0, 15.0}));
  EXPECT_EQ(sc.lidar->mount, (slam::core::Vec6{0.05, 0.0, 0.1, 0.0, 0.0, 0.0}));
  EXPECT_EQ(sc.lidar->every, 1);
}

TEST(Loader, RejectsInvalidWorldAndLidarSettings) {
  const std::string p = "[1, 1, 0, 0, 0, 0]";
  const std::string spline =
      "spline: {tick: 0.1, knot: 0.5, control: [" + p + ", " + p + ", " + p + ", " + p + "]}\n";
  const std::string floor = "world: {planes: [{normal: [0, 0, 1], offset: 0}]}\n";
  auto lidar = [](const std::string& changed) {
    std::string out = "lidar: {";
    for (const std::string& field :
         {"rings: 2", "columns: 8", "elevation_deg: [-10, 10]", "range_min: 0.5", "range_max: 9",
          "sigma_range: 0", "resolution: 0.01"}) {
      std::string key = field.substr(0, field.find(':'));
      out += (changed.substr(0, changed.find(':')) == key ? changed : field) + ", ";
    }
    return out + "every: 1}\n";
  };
  auto load = [&](const std::string& motion, const std::string& world, const std::string& sensor) {
    load_scenario(slam::test::write_temp(
        "bad.yaml", "map: " + slam::test::repo_path("maps/grid/room03.yaml") + "\n" + motion +
                        "sensor: {type: landmarks, range_max: 5.0, sigma_range: 0.05, "
                        "sigma_bearing: 0.03}\nlandmarks: [[3.375, 2.625]]\n"
                        "odom_noise: {sigma_xy: 0, sigma_theta: 0}\n" + world + sensor +
                        "seed: 1\n"));
  };
  EXPECT_NO_THROW(load(spline, floor, lidar("")));
  EXPECT_NO_THROW(load("path: [[1, 1], [2, 1]]\nstep_meters: 0.5\n", floor, ""));
  for (const std::string& bad :
       {"rings: 0", "columns: 1.5", "elevation_deg: [15, -15]", "elevation_deg: [-15, 0, 15]",
        "elevation_deg: [-91, 0]", "range_max: 0.5", "sigma_range: -0.1", "resolution: 0"}) {
    EXPECT_THROW(load(spline, floor, lidar(bad)), std::runtime_error) << bad;
  }
  for (const std::string& bad :
       {"planes: [{normal: [0, 0, 0], offset: 1}]", "boxes: [{min: [0, 0, 0], max: [1, 0, 1]}]",
        "poles: [{x: 1, y: 1, radius: 0, z_min: 0, z_max: 1}]",
        "poles: [{x: 1, y: 1, radius: 1, z_min: 0, z_max: 0}]", "planes: []"}) {
    EXPECT_THROW(load(spline, "world: {" + bad + "}\n", ""), std::runtime_error) << bad;
  }
  EXPECT_THROW(load(spline, "", lidar("")), std::runtime_error);
  EXPECT_THROW(load("poses3: [" + p + "]\n", floor, lidar("")), std::runtime_error);
}
