// Pinhole camera: hand-computed projections, visibility, noise statistics, descriptors —
// the C++ mirror of python/tests/test_camera.py.

#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/camera.hpp"
#include "slam/core/points.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/sim.hpp"
#include "test_util.hpp"

using namespace slam::core;

namespace {

CameraConfig exact() {
  CameraConfig c;
  c.width = 640;
  c.height = 480;
  c.fx = 400.0;
  c.fy = 300.0;
  c.cx = 320.0;
  c.cy = 240.0;
  c.depth_min = 0.5;
  c.depth_max = 10.0;
  return c;
}

// n frames of unoccluded points; the default pose looks along world z from the origin.
std::vector<Step> frames(const CameraConfig& config, const std::vector<Vec3>& points, int n = 1,
                         const Pose3& pose = {}) {
  std::vector<Descriptor> descriptors;
  if (config.descriptor_flip) descriptors = place_descriptors(points.size(), 42);
  CameraSimulator simulator(config, points, descriptors,
                            [](const Vec3&, const Vec3&) { return false; }, 42);
  std::vector<Step> out(static_cast<size_t>(n));
  for (Step& step : out) simulator.observe(pose, step);
  return out;
}

double mean(const std::vector<double>& values) {
  double sum = 0.0;
  for (double v : values) sum += v;
  return sum / static_cast<double>(values.size());
}

}  // namespace

TEST(Camera, ProjectionByHand) {
  // The body stands at (1, 2) and faces +y; the camera sits 0.5 m above it. The point is
  // 2 m ahead, 0.5 m to the left and 0.5 m above the camera: (x, y, z) = (-0.5, -0.5, 2).
  CameraConfig camera = exact();
  camera.mount = {0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
  Pose3 pose = camera_pose(lift(Pose{1.0, 2.0, kPi / 2}), camera);
  Step step = frames(camera, {{0.5, 4.0, 1.0}}, 1, pose)[0];
  ASSERT_EQ(step.features.size(), 1u);
  EXPECT_NEAR(step.features[0].u, 220.0, 1e-12);
  EXPECT_NEAR(step.features[0].v, 165.0, 1e-12);
  EXPECT_EQ(step.features[0].id, 0);
  EXPECT_FALSE(step.features[0].u_right || step.features[0].descriptor);
  EXPECT_EQ(step.feature_ids, (std::vector<int>{0}));
}

TEST(Camera, VisibilityLimits) {
  std::vector<Vec3> points{{0.0, 0.0, 0.5},  {0.0, 0.0, 0.49}, {0.0, 0.0, 10.0},
                           {0.0, 0.0, 10.1}, {0.0, 0.0, -2.0}, {-1.6, 0.0, 2.0},
                           {1.6, 0.0, 2.0},  {0.0, -1.6, 2.0}, {0.0, 1.6, 2.0}};
  EXPECT_EQ(frames(exact(), points)[0].feature_ids, (std::vector<int>{0, 2, 5, 7}));
}

TEST(Camera, WallsHidePoints) {
  auto grid = slam::test::make_grid({"......", "......", "...#..", "......", "......"});
  PointsConfig points;
  points.listed = {{2.99, 2.5, 0.0}, {5.0, 2.5, 0.0}, {5.0, 4.5, 0.0}};
  SensorConfig sensor;
  sensor.type = "beam";
  sensor.range_max = 1.0;
  sensor.has_beams = sensor.has_fov_deg = true;
  sensor.beams = 2;
  sensor.fov_deg = 10.0;
  CameraConfig camera = exact();
  camera.baseline = 1.2;
  camera.width = 2000;
  camera.cx = 1000.0;
  std::vector<Vec6> poses3{{1.5, 2.5, 0.0, 0.0, 0.0, 0.0}};
  auto run = [&](const PointsConfig* p) {
    return build_episode(grid, {}, 1.0, sensor, nullptr, 0.0, 0.0, 1, nullptr, &camera, p, &poses3);
  };
  Step step = run(&points).steps[0];
  EXPECT_EQ(step.feature_ids, (std::vector<int>{0, 2}));
  // The right camera at y = 1.3 sees point 0; the wall hides point 2 from it.
  ASSERT_TRUE(step.features[0].u_right.has_value());
  EXPECT_NEAR(*step.features[0].u_right, 1000.0 - 400.0 * 1.2 / 1.49, 1e-9);
  EXPECT_FALSE(step.features[1].u_right.has_value());
  EXPECT_THROW(run(nullptr), std::runtime_error);  // a camera without points
}

TEST(Camera, EmpiricalRatesAndPixelNoise) {
  const int n = 5000;
  CameraConfig camera = exact();
  camera.sigma_pixel = 1.5;
  camera.p_detect = 0.7;
  camera.p_outlier = 0.2;
  camera.false_rate = 2.0;
  camera.baseline = 0.2;
  Vec3 point{0.5, 0.3, 4.0};
  Pixel truth = project(camera, point);
  double inliers = 0, outliers = 0, spurious = 0;
  std::vector<double> squared, squared_right;
  for (const Step& step : frames(camera, {point}, n)) {
    for (size_t k = 0; k < step.features.size(); ++k) {
      const Feature& f = step.features[k];
      if (!f.id.has_value()) {
        ++spurious;
      } else if (step.feature_ids[k] < 0) {
        ++outliers;
        EXPECT_FALSE(f.u_right.has_value());
      } else {
        ++inliers;
        squared.push_back(std::pow(f.u - truth.u, 2));
        squared.push_back(std::pow(f.v - truth.v, 2));
        squared_right.push_back(std::pow(f.u_right.value() - (truth.u - 20.0), 2));
      }
    }
  }
  EXPECT_NEAR((inliers + outliers) / n, 0.7, 0.03);
  EXPECT_NEAR(outliers / (inliers + outliers), 0.2, 0.03);
  EXPECT_NEAR(spurious / n, 2.0, 0.08);
  EXPECT_NEAR(std::sqrt(mean(squared)), 1.5, 0.06);
  EXPECT_NEAR(std::sqrt(mean(squared_right)), 1.5, 0.08);
}

TEST(Camera, NoiseThatLeavesTheImageDropsTheObservation) {
  CameraConfig camera = exact();
  camera.sigma_pixel = 1.0;
  size_t kept = 0;
  for (const Step& s : frames(camera, {{-1.6, 0.0, 2.0}}, 4000)) kept += s.features.size();
  EXPECT_NEAR(static_cast<double>(kept) / 4000, 0.5, 0.03);
  camera.baseline = 0.2;
  double right = 0;
  for (const Step& s : frames(camera, {{-3.0, 0.0, 4.0}}, 4000)) {
    ASSERT_EQ(s.features.size(), 1u);
    right += s.features[0].u_right.has_value() ? 1.0 : 0.0;
  }
  EXPECT_NEAR(right / 4000, 0.5, 0.03);
  // Outside the right image already without noise.
  EXPECT_FALSE(frames(camera, {{-3.1, 0.0, 4.0}})[0].features[0].u_right.has_value());
}

TEST(Camera, HiddenIdsAreShuffled) {
  CameraConfig camera = exact();
  camera.ids_given = false;
  double first_is_zero = 0;
  for (const Step& s : frames(camera, {{0.0, 0.0, 4.0}, {0.1, 0.0, 4.0}}, 3000)) {
    ASSERT_EQ(s.features.size(), 2u);
    EXPECT_FALSE(s.features[0].id.has_value());
    EXPECT_EQ(s.features[0].u, s.feature_ids[0] == 0 ? 320.0 : 330.0);
    first_is_zero += s.feature_ids[0] == 0 ? 1.0 : 0.0;
  }
  EXPECT_NEAR(first_is_zero / 3000, 0.5, 0.04);
}

TEST(Camera, DescriptorBitErrors) {
  Rng rng(7);
  Descriptor zero{};
  double flipped = 0;
  for (int k = 0; k < 4000; ++k) flipped += hamming(flip_bits(rng, zero, 0.1), zero);
  EXPECT_NEAR(flipped / (4000 * 256), 0.1, 0.002);
  Rng untouched(7);
  EXPECT_EQ(flip_bits(untouched, zero, 0.0), zero);
  EXPECT_EQ(untouched.next_u64(), Rng(7).next_u64());

  CameraConfig camera = exact();
  camera.descriptor_flip = 0.05;
  camera.false_rate = 3.0;
  std::vector<Vec3> points{{0.0, 0.0, 4.0}, {0.1, 0.0, 4.0}};
  std::vector<double> same;
  std::vector<Step> steps = frames(camera, points, 1001);
  for (size_t k = 0; k + 1 < steps.size(); ++k) {
    same.push_back(hamming(*steps[k].features[0].descriptor, *steps[k + 1].features[0].descriptor));
    for (const Feature& f : steps[k].features) EXPECT_TRUE(f.descriptor.has_value());
  }
  EXPECT_NEAR(mean(same), 256 * 2 * 0.05 * 0.95, 1.0);
}

TEST(Points, WallFacesBoxAndOrder) {
  auto grid = slam::test::make_grid({"...", ".#.", "..."});
  PointsConfig config;
  config.listed = {{9.0, 9.0, 9.0}};
  config.walls = WallPoints{400, 0.5, 1.5};
  config.box = BoxPoints{50, {0.0, 1.0, 2.0}, {1.0, 3.0, 2.5}};
  std::vector<Vec3> points = place_points(config, grid, 3);
  ASSERT_EQ(points.size(), 451u);
  EXPECT_EQ(points[0], (Vec3{9.0, 9.0, 9.0}));
  for (size_t k = 1; k <= 400; ++k) {
    // Every point is kWallOffset outside the square [1, 2] x [1, 2].
    double out_x = std::max(1.0 - points[k][0], points[k][0] - 2.0);
    double out_y = std::max(1.0 - points[k][1], points[k][1] - 2.0);
    EXPECT_NEAR(std::max(out_x, out_y), kWallOffset, 1e-12);
  }
  for (size_t k = 401; k < 451; ++k) {
    for (size_t axis = 0; axis < 3; ++axis) {
      EXPECT_GE(points[k][axis], config.box->low[axis]);
      EXPECT_LT(points[k][axis], config.box->high[axis]);
    }
  }
  EXPECT_THROW(place_points(config, slam::test::make_grid({"...", "..."}), 3), std::runtime_error);
}
