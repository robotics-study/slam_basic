// foundations/lie_groups and visual_geometry tests. The doubles are those of
// python/tests/test_visual_geometry_golden.py, compared bit for bit.

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/camera.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/ransac.hpp"
#include "slam/core/se3.hpp"
#include "slam/foundations/lie_groups.hpp"
#include "slam/visual_geometry/camera_model.hpp"
#include "slam/visual_geometry/epipolar_geometry.hpp"
#include "slam/visual_geometry/line_fitting.hpp"
#include "slam/visual_geometry/triangulation.hpp"

using namespace slam::core;
using namespace slam::foundations;
using namespace slam::visual_geometry;

namespace {

CameraConfig test_camera() {
  CameraConfig camera;
  camera.width = 640;
  camera.height = 480;
  camera.fx = camera.fy = 420.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  return camera;
}

const Pose3 kMotion{so3_exp({0.05, -0.2, 0.04}), {-0.6, 0.1, 0.2}};

Point noisy(const Vec3& p, double sigma, Rng& rng) {
  Pixel z = project(test_camera(), p);
  z.u += rng.gaussian(0.0, sigma);
  z.v += rng.gaussian(0.0, sigma);
  const Vec3 ray = back_project(test_camera(), z);
  return {ray[0], ray[1]};
}

struct Pairs {
  std::vector<Point> p, q;
};

Pairs two_views(int count, double sigma, Rng& rng, bool plane = false) {
  Pairs out;
  for (int k = 0; k < count; ++k) {
    const double x = 3.0 * rng.uniform01() - 1.5;
    const double y = 2.0 * rng.uniform01() - 1.0;
    const Vec3 point{x, y, plane ? 4.0 + 0.3 * x : 2.5 + 3.0 * rng.uniform01()};
    out.p.push_back(noisy(point, sigma, rng));
    out.q.push_back(noisy(act(kMotion, point), sigma, rng));
  }
  return out;
}

}  // namespace

TEST(LieGroups, DoublesSharedWithPython) {
  Matrix covariance(6, Vector(6, 0.001));
  for (size_t i = 0; i < 6; ++i) covariance[i][i] = 0.01;
  const UncertainPose a{from_degrees({1.0, 2.0, 0.5, 10.0, -20.0, 60.0}), covariance};
  const UncertainPose b = repeat(a.mean, a, 3).back();
  EXPECT_EQ(b.covariance[0][4], -0x1.98323394d2c56p-7);
  EXPECT_EQ(b.covariance[2][2], 0x1.c9db49d653dccp-3);
  EXPECT_EQ(inverted(b).covariance[1][3], 0x1.0b5a6d9f0d3e6p-4);
  EXPECT_EQ(b.mean.t[0], -0x1.3cf386f913733p+1);
  EXPECT_EQ(geodesic(a.mean.r, b.mean.r, 0.3)[1], -0x1.0a8b08f31d34bp-2);
  EXPECT_EQ(angle_between(a.mean.r, b.mean.r), 0x1.6eb54f875794dp+1);
}

TEST(LieGroups, ErrorInvertsPerturbAndEulerReachesItsEnds) {
  const Pose3 mean = from_degrees({1.0, 2.0, 0.5, 10.0, 20.0, 30.0});
  const Vector xi{0.1, -0.2, 0.3, 0.4, -0.5, 0.6};
  const Vector back = error(mean, perturb(mean, xi));
  for (size_t k = 0; k < 6; ++k) EXPECT_NEAR(back[k], xi[k], 1e-14);
  EXPECT_EQ(euler_interpolation({0.2, -0.3, 0.1}, {1.4, 1.2, 2.0}, 0.0), from_rpy(0.2, -0.3, 0.1));
}

TEST(LieGroups, TwoStepExampleOfThePage) {
  UncertainPose step{Pose3{kIdentity, {1.0, 0.0, 0.0}}, zeros(6, 6)};
  step.covariance[5][5] = 0.01;
  const Matrix out = planar(repeat(Pose3{}, step, 2).back().covariance);
  const Matrix expected{{0.0, 0.0, 0.0}, {0.0, 0.01, 0.01}, {0.0, 0.01, 0.02}};
  for (size_t r = 0; r < 3; ++r) {
    for (size_t c = 0; c < 3; ++c) EXPECT_NEAR(out[r][c], expected[r][c], 1e-17);
  }
  EXPECT_TRUE(std::isinf(squared_distance({1.0, 0.0, 0.0}, out)));
  EXPECT_NEAR(squared_distance({3.0, 2.0}, {{9.0, 0.0}, {0.0, 1.0}}), 5.0, 1e-15);
}

TEST(Ransac, RequiredSamplesMatchTheTable) {
  EXPECT_EQ(required_samples(0.5, 2, 0.99, 1000000), 17);
  EXPECT_EQ(required_samples(0.5, 8, 0.99, 1000000), 1177);
  EXPECT_EQ(required_samples(1.0, 2, 0.99, 100), 1);
  EXPECT_EQ(required_samples(0.0, 2, 0.99, 100), 100);
  EXPECT_EQ(required_samples(0.01, 8, 0.99, 100), 100);
}

TEST(Ransac, LineDoublesSharedWithPython) {
  Rng rng(5);
  const std::vector<Point> points =
      wall_scan({0.5, 1.0}, {7.5, 3.0}, 30, 12, 0.03, {0.0, 0.0}, {8.0, 6.0}, rng);
  const auto found = ransac_line(points, 0.09, rng);
  ASSERT_TRUE(found);
  EXPECT_EQ(found->first, (Line{-0x1.1815c077be3b9p-2, 0x1.ec79b95748e4ap-1, 0x1.a4cee1c48da04p-1}));
  EXPECT_EQ(found->second.inliers.size(), 20U);
  EXPECT_EQ(found->second.trials.size(), 11U);
  EXPECT_EQ(found->second.trials.back().sample, (std::vector<int>{27, 28}));
}

TEST(Ransac, DegenerateInput) {
  Rng rng(1);
  EXPECT_FALSE(ransac_line({{1.0, 1.0}}, 0.1, rng));
  EXPECT_FALSE(ransac_line(std::vector<Point>(5, Point{1.0, 1.0}), 0.1, rng, 0.99, 10));
  EXPECT_THROW(ransac_line({{1.0, 1.0}, {2.0, 1.0}}, 0.1, rng, 1.0), std::invalid_argument);
}

TEST(CameraModel, DoublesSharedWithPython) {
  const auto back = undistort({-0.25, 0.06, 0.001, -0.002}, 0.3, -0.2);
  ASSERT_TRUE(back);
  EXPECT_EQ(back->x, 0x1.3ecc2d6f09205p-2);
  EXPECT_EQ(back->y, -0x1.a8f6df91ebac2p-3);
  EXPECT_EQ(radius_limit({-0.5, 0.1}), 0x1.0000000000000p+0);
  const Intrinsics k{420.0, 415.0, 325.0, 238.0};
  const std::vector<Point> corners = board_corners(6, 5, 0.1);
  Rng rng(3);
  std::vector<std::vector<Point>> views;
  for (const Vec6& board : std::vector<Vec6>{{0.05, 0.0, 1.0, 25.0, 0.0, 0.0},
                                             {-0.1, 0.05, 1.1, 0.0, 30.0, 5.0},
                                             {0.0, -0.1, 1.0, -30.0, 10.0, 0.0}}) {
    views.push_back(observe_board(k, {-0.25, 0.06}, from_degrees(board), corners, 0.3, rng));
  }
  const auto c = calibrate(corners, views);
  ASSERT_TRUE(c);
  EXPECT_EQ(c->intrinsics.fx, 0x1.a0ccf81239c28p+8);
  EXPECT_EQ(c->intrinsics.cy, 0x1.de88c75be1e1ap+7);
  EXPECT_EQ(c->distortion.k1, -0x1.0527602dbe829p-2);
  EXPECT_EQ(c->rms, 0x1.1243735f17d4dp-2);
  EXPECT_EQ(c->sigma[0], 0x1.ffbe58538bddcp+1);
  EXPECT_EQ(c->closed_form.fx, 0x1.7cb442d5bd3fbp+8);
  EXPECT_EQ(c->boards[2].t[2], 0x1.fc72b3a729771p-1);
  EXPECT_EQ(c->iterations, 14);
  const Matrix j = pose_jacobian(test_camera(), {0.4, -0.3, 2.0});
  EXPECT_EQ(j[0][3], -0x1.9333333333333p+3);
  EXPECT_EQ(j[1][4], 0x1.9333333333334p+3);
}

TEST(CameraModel, UndistortRejectsPointsOutsideTheLensRegion) {
  const Distortion lens{-0.3};
  const double edge = distort(lens, radius_limit(lens), 0.0).x;
  EXPECT_TRUE(undistort(lens, 0.999 * edge, 0.0));
  EXPECT_FALSE(undistort(lens, 1.05 * edge, 0.0));
  EXPECT_TRUE(std::isinf(radius_limit({0.1, 0.1})));
  EXPECT_TRUE(std::isinf(radius_limit({-0.3, 0.2})));
}

TEST(CameraModel, FrontalViewsDoNotDetermineTheCamera) {
  const Mat3 frontal{420.0, 0.0, 325.0, 0.0, 415.0, 238.0, 0.0, 0.0, 1.0};
  EXPECT_FALSE(intrinsics_from_homographies({frontal, frontal}));
}

TEST(TwoViews, DoublesSharedWithPython) {
  Rng rng(4);
  auto [p, q] = two_views(40, 0.5, rng);
  for (size_t k = 0; k < 12; ++k) {
    const double x = 1.4 * rng.uniform01() - 0.7;
    q[k] = {x, rng.uniform01() - 0.5};
  }
  const auto found = estimate_relative_pose(p, q, 1.5 / 420.0, rng);
  ASSERT_TRUE(found);
  EXPECT_EQ(found->linear.t[0], -0x1.e500590e8e178p-1);
  EXPECT_EQ(found->refined.t[0], -0x1.de6c6be663701p-1);
  EXPECT_EQ(found->refined.t[2], 0x1.48f68a2b10d96p-2);
  EXPECT_EQ(found->refined.r[2], -0x1.97c9936701edep-3);
  EXPECT_EQ(constraint_singular_values(p, q)[8], 0x1.094feb8e01b13p+1);
  EXPECT_EQ(found->inliers.size(), 29U);
  EXPECT_EQ(found->trials.size(), 548U);
  EXPECT_EQ(found->in_front, (std::vector<int>{0, 22, 0, 0}));

  const std::vector<Pose3> cameras{Pose3{}, inverse(kMotion)};
  const auto start = triangulate(cameras, {p[20], q[20]});
  ASSERT_TRUE(start);
  const std::vector<Pixel> pixels{{420.0 * p[20].x + 320.0, 420.0 * p[20].y + 240.0},
                                  {420.0 * q[20].x + 320.0, 420.0 * q[20].y + 240.0}};
  const Vec3 best = refine(cameras, test_camera(), pixels, *start);
  const auto covariance = point_covariance(cameras, test_camera(), 0.5, best);
  ASSERT_TRUE(covariance);
  EXPECT_EQ((*start)[2], 0x1.14652f2534fbep+2);
  EXPECT_EQ(best[2], 0x1.1465c189c4a9dp+2);
  EXPECT_EQ((*covariance)[2][2], 0x1.d989abae1942ep-9);
  EXPECT_EQ((*covariance)[0][1], -0x1.686cc4b7651b8p-16);
  EXPECT_EQ(reprojection_error(cameras, test_camera(), pixels, best), 0x1.2b2dadc4b3143p-2);
  EXPECT_EQ(parallax(cameras[0], cameras[1], best), 0x1.e4cf24d83eb1bp-4);
  EXPECT_EQ(*inverse_depth(kMotion, p[20], q[20]), 0x1.da2e01aa7c644p-3);
}

TEST(TwoViews, PlanarSceneLeavesAThreeDimensionalNullSpace) {
  Rng rng(3);
  const auto [p, q] = two_views(30, 0.0, rng);
  const Vector general = constraint_singular_values(p, q);
  EXPECT_GT(general[7], 1e-3);
  EXPECT_LT(general[8], 1e-13);
  const auto [a, b] = two_views(30, 0.0, rng, true);
  const Vector plane = constraint_singular_values(a, b);
  EXPECT_GT(plane[5], 1e-3);
  EXPECT_LT(plane[6], 1e-13);
  const Mat3 h = homography(a, b);
  for (size_t i = 0; i < a.size(); ++i) {
    EXPECT_NEAR(transfer(h, a[i]).x, b[i].x, 1e-12);
    EXPECT_NEAR(transfer(h, a[i]).y, b[i].y, 1e-12);
  }
}

TEST(TwoViews, DepthOfTheExampleAndItsDeviation) {
  const std::vector<Pose3> side{Pose3{}, Pose3{kIdentity, {1.0, 0.0, 0.0}}};
  const auto x = triangulate(side, {{0.25, 0.0}, {-0.25, 0.0}});
  ASSERT_TRUE(x);
  EXPECT_NEAR((*x)[0], 0.5, 1e-15);
  EXPECT_NEAR((*x)[2], 2.0, 1e-14);
  EXPECT_FALSE(triangulate(side, {{0.25, 0.0}, {0.25, 0.0}}));
  EXPECT_NEAR(depth_std(4.0, 0.4, 420.0, 0.5), 16.0 * inverse_depth_std(0.4, 420.0, 0.5), 1e-15);
  EXPECT_TRUE(std::isinf(depth_interval(0.1, 0.05, 2.0).second));
  EXPECT_FALSE(point_covariance({Pose3{}, Pose3{}}, test_camera(), 0.5, {0.0, 0.0, 4.0}));
  EXPECT_FALSE(inverse_depth(Pose3{kIdentity, {0.0, 0.0, -1.0}}, {0.0, 0.0}, {0.0, 0.0}));
}
