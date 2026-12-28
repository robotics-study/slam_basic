// visual_geometry/perspective_n_point and bundle_adjustment tests, with the core modules
// they use. The doubles are those of python/tests/test_multi_view_golden.py, bit for bit.

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/camera.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/reprojection.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/similarity.hpp"
#include "slam/visual_geometry/bundle_adjustment.hpp"
#include "slam/visual_geometry/perspective_n_point.hpp"

using namespace slam::core;
using namespace slam::visual_geometry;

namespace {

CameraConfig stereo_camera() {
  CameraConfig camera;
  camera.width = 640;
  camera.height = 480;
  camera.fx = camera.fy = 420.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.baseline = 0.12;
  return camera;
}

const Pose3 kPose{so3_exp({0.2, -0.3, 0.1}), {0.4, -0.2, 0.3}};

double distance(const Vec3& a, const Vec3& b) {
  return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) +
                   (a[2] - b[2]) * (a[2] - b[2]));
}

struct Scene {
  std::vector<Vec3> points;
  std::vector<Pixel> pixels;
  std::vector<Point> rays;
};

Scene pnp_scene(double sigma = 1.0, bool outliers = true) {
  const CameraConfig camera = stereo_camera();
  Rng rng(21);
  Scene out;
  for (int k = 0; k < 40; ++k) {
    const double x = 3.0 * rng.uniform01() - 1.5;
    const double y = 2.0 * rng.uniform01() - 1.0;
    const Vec3 p{x, y, 2.5 + 3.0 * rng.uniform01()};
    out.points.push_back(act(kPose, p));
    Pixel z = project(camera, p);
    z.u += rng.gaussian(0.0, sigma);
    z.v += rng.gaussian(0.0, sigma);
    out.pixels.push_back(z);
  }
  for (size_t k = 0; outliers && k < 10; ++k) {
    const double u = 640.0 * rng.uniform01();
    out.pixels[k] = {u, 480.0 * rng.uniform01()};
  }
  for (const Pixel& z : out.pixels) {
    const Vec3 ray = back_project(camera, z);
    out.rays.push_back({ray[0], ray[1]});
  }
  return out;
}

template <class T>
std::vector<T> part(const std::vector<T>& v, size_t from, size_t to) {
  return {v.begin() + static_cast<long>(from), v.begin() + static_cast<long>(to)};
}

struct BundleScene {
  Bundle start;
  std::vector<Observation> observations;
};

BundleScene bundle_scene() {
  const CameraConfig camera = stereo_camera();
  Rng rng(23);
  std::vector<Pose3> truth;
  for (int i = 0; i < 4; ++i) {
    truth.push_back({so3_exp({0.0, -0.1 * i, 0.02 * i}), {0.35 * i, 0.03 * i, 0.0}});
  }
  std::vector<Vec3> points;
  for (int k = 0; k < 24; ++k) {
    const double x = 3.0 * rng.uniform01() - 1.0;
    const double y = 2.0 * rng.uniform01() - 1.0;
    points.push_back({x, y, 2.5 + 2.0 * rng.uniform01()});
  }
  BundleScene out;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 24; ++j) {
      const Vec3 p = act_inverse(truth[static_cast<size_t>(i)], points[static_cast<size_t>(j)]);
      Vector pixel = predict_pixel(camera, p, i >= 2);
      for (double& a : pixel) a += rng.gaussian(0.0, 1.0);
      out.observations.push_back({i, j, pixel});
    }
  }
  out.observations[30].pixel[0] += 40.0;
  out.start.poses.push_back(truth[0]);
  for (size_t i = 1; i < 4; ++i) {
    double d[6];
    for (double& x : d) x = rng.gaussian(0.0, 0.03);
    out.start.poses.push_back(compose(truth[i], se3_exp({d[0], d[1], d[2]}, {d[3], d[4], d[5]})));
  }
  for (const Vec3& p : points) {
    const double dx = rng.gaussian(0.0, 0.1);
    const double dy = rng.gaussian(0.0, 0.1);
    out.start.points.push_back({p[0] + dx, p[1] + dy, p[2] + rng.gaussian(0.0, 0.1)});
  }
  return out;
}

}  // namespace

TEST(PerspectiveNPoint, RealRoots) {
  EXPECT_EQ(real_roots({0.0, 2.0, -4.0}), Vector{2.0});
  EXPECT_TRUE(real_roots({5.0}).empty());
  EXPECT_TRUE(real_roots({1.0, 0.0, 1.0}).empty());
  EXPECT_EQ(real_roots({1.0, -2.0, 1.0}), Vector{1.0});
  const Vector found = real_roots({1.0, -10.0, 35.0, -50.0, 24.0});
  ASSERT_EQ(found.size(), 4U);
  for (size_t k = 0; k < 4; ++k) EXPECT_NEAR(found[k], static_cast<double>(k + 1), 1e-12);
}

TEST(PerspectiveNPoint, SymmetricExampleHasFourSolutions) {
  const double z = std::sqrt(3.0), half = 0.5 * std::sqrt(3.0);
  const std::vector<Vec3> points{{1.0, 0.0, z}, {-0.5, half, z}, {-0.5, -half, z}};
  std::vector<Point> rays;
  for (const Vec3& p : points) rays.push_back({p[0] / p[2], p[1] / p[2]});
  const std::vector<Vec3> found = distances(triangle(points, rays));
  ASSERT_EQ(found.size(), 4U);
  int quarter = 0;
  for (const Vec3& s : found) {
    const double ratio = std::min({s[0], s[1], s[2]}) / std::max({s[0], s[1], s[2]});
    quarter += std::abs(ratio - 0.25) < 1e-9 ? 1 : 0;
  }
  EXPECT_EQ(quarter, 3);
  EXPECT_TRUE(p3p({{0.0, 0.0, 2.0}, {1.0, 0.0, 2.0}, {2.0, 0.0, 2.0}},
                  {{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}})
                  .empty());
}

TEST(PerspectiveNPoint, ExactWithoutNoise) {
  const Scene s = pnp_scene(0.0, false);
  double best = 1.0;
  for (const Pose3& p : p3p(part(s.points, 0, 3), part(s.rays, 0, 3))) {
    best = std::min(best, distance(p.t, kPose.t));
  }
  EXPECT_LT(best, 1e-9);
  const auto pose = epnp(s.points, s.rays);
  ASSERT_TRUE(pose);
  EXPECT_LT(distance(pose->t, kPose.t), 1e-9);
  EXPECT_THROW(epnp(part(s.points, 0, 4), part(s.rays, 0, 4)), std::invalid_argument);
  std::vector<Vec3> flat;
  std::vector<Point> rays;
  for (const Vec3& x : part(s.points, 0, 8)) {
    flat.push_back({x[0], x[1], 4.0});
    const Vec3 p = act_inverse(kPose, flat.back());
    rays.push_back({p[0] / p[2], p[1] / p[2]});
  }
  EXPECT_EQ(control_points(flat).points.size(), 3U);
  EXPECT_LT(distance(epnp(flat, rays)->t, kPose.t), 1e-8);
}

TEST(PerspectiveNPoint, DoublesSharedWithPython) {
  const CameraConfig camera = stereo_camera();
  const Scene s = pnp_scene();
  const std::vector<Pose3> poses = p3p(part(s.points, 10, 13), part(s.rays, 10, 13));
  ASSERT_EQ(poses.size(), 2U);
  EXPECT_EQ(poses[0].t, (Vec3{0x1.49f1b636df904p-1, -0x1.4ae3e3377a0b7p-2, 0x1.6eac1b287e038p-2}));
  EXPECT_EQ(poses[1].t, (Vec3{0x1.eccd23b4165dcp-1, 0x1.6ea3f94e09756p-1, 0x1.33c9deadd3e4cp+2}));

  const std::vector<Vec3> points = part(s.points, 10, 40);
  const auto linear = epnp(points, part(s.rays, 10, 40));
  ASSERT_TRUE(linear);
  EXPECT_EQ(linear->t, (Vec3{0x1.a59e8461f7a64p-2, -0x1.8e5a2beead68cp-3, 0x1.3546d14fcc590p-2}));
  EXPECT_EQ(linear->r[1], -0x1.0095b0bbc318dp-3);
  const auto covariance = pose_covariance(camera, points, *linear, 1.0);
  ASSERT_TRUE(covariance);
  EXPECT_EQ((*covariance)[0][4], -0x1.29681a19310a3p-16);
  EXPECT_EQ((*covariance)[5][5], 0x1.604b3a68a29f0p-19);
  EXPECT_FALSE(pose_covariance(camera, part(points, 0, 2), kPose, 1.0));
  const Similarity3 fit = align_points(part(s.points, 0, 6), part(s.points, 6, 12), true);
  EXPECT_EQ(fit.s, 0x1.637076d357a14p-1);
  EXPECT_EQ(fit.t[2], 0x1.6cbd3ab2cac5ep+1);

  Rng rng(22);
  const auto found = estimate_pose(camera, s.points, s.pixels, 3.0, rng);
  ASSERT_TRUE(found);
  EXPECT_EQ(found->minimal.t,
            (Vec3{0x1.7fc7da20e4d16p-2, -0x1.ae5bf596d4b7ep-3, 0x1.4434f0e391e70p-2}));
  EXPECT_EQ(found->refined.t,
            (Vec3{0x1.9edc1e3585304p-2, -0x1.9f0028b374821p-3, 0x1.3249870cfb00cp-2}));
  EXPECT_EQ(found->refined.r[5], -0x1.af19f54294134p-3);
  EXPECT_EQ(found->inliers.size(), 30U);
  EXPECT_EQ(found->trials.size(), 10U);
  EXPECT_FALSE(estimate_pose(camera, part(s.points, 0, 8), part(s.pixels, 0, 8), 0.01, rng, 0.99, 20));
  EXPECT_TRUE(std::isinf(pixel_error(camera, kPose, act(kPose, {0.0, 0.0, -1.0}), {0.0, 0.0})));
}

TEST(Similarity3, RecoversTheTransform) {
  const Scene s = pnp_scene(0.0, false);
  const Similarity3 truth{1.7, kPose.r, kPose.t};
  std::vector<Vec3> target;
  for (const Vec3& p : s.points) target.push_back(act(truth, p));
  const Similarity3 found = align_points(s.points, target, true);
  EXPECT_NEAR(found.s, 1.7, 1e-12);
  EXPECT_LT(distance(rigid(found).t, kPose.t), 1e-12);
  EXPECT_EQ(align_points(s.points, target, false).s, 1.0);
}

TEST(BundleAdjustment, DoublesSharedWithPython) {
  const CameraConfig camera = stereo_camera();
  const BundleScene s = bundle_scene();
  BundleOptions options;
  options.huber = 2.0;
  const BundleResult found = bundle_adjust(camera, s.start, s.observations, options);
  const Iteration& last = found.result.history.back();
  EXPECT_EQ(found.result.status, Status::Converged);
  EXPECT_EQ(found.result.history.size(), 12U);
  EXPECT_EQ(last.cost, 0x1.9ba9952df252fp+7);
  EXPECT_EQ(last.nnz, 1611);
  EXPECT_EQ(found.bundle.poses[3].t,
            (Vec3{0x1.14517e7e40131p+0, 0x1.88488e45b2194p-4, 0x1.ca3727608a133p-7}));
  EXPECT_EQ(found.bundle.points[23],
            (Vec3{0x1.ae0b17ea5f81fp+0, -0x1.3f238d49d13d1p-1, 0x1.7f55442d823adp+1}));

  const System system = normal_equations(camera, s.start, s.observations);
  const ReducedSystem reduced = reduced_system(system, 4);
  EXPECT_EQ(reduced.s[0][0], 0x1.146eb803aab40p+18);
  EXPECT_EQ(reduced.s[3][16], 0x1.81b8e6e726999p+14);
  EXPECT_EQ(reduced.rhs[7], -0x1.602b8b74d9e08p+12);
  const auto gauge = gauge_directions(s.start);
  EXPECT_EQ(gauge[4][2][0], -0x1.6ea34fff0af85p-3);
  EXPECT_EQ(gauge[6][9][1], 0x1.d6f80dedfe6d4p-3);
}

TEST(BundleAdjustment, ReducedSystemGivesTheStepOfTheFullOne) {
  const BundleScene s = bundle_scene();
  const System system = normal_equations(stereo_camera(), s.start, s.observations);
  const auto factor = factorize(system, points_first(4, system.free));
  ASSERT_TRUE(factor);
  std::vector<Vector> rhs = system.b;
  for (Vector& block : rhs) {
    for (double& x : block) x = -x;
  }
  const std::vector<Vector> step = factor->solve(rhs);
  const ReducedSystem reduced = reduced_system(system, 4);
  const auto low = cholesky(reduced.s);
  ASSERT_TRUE(low);
  Vector right = reduced.rhs;
  for (double& x : right) x = -x;
  const Vector small = solve_cholesky(*low, right);
  for (size_t k = 0; k < 3; ++k) {
    for (size_t r = 0; r < 6; ++r) EXPECT_NEAR(small[6 * k + r], step[k + 1][r], 1e-10);
  }
}

TEST(BundleAdjustment, UnseenPointAndFixedPosesStay) {
  BundleScene s = bundle_scene();
  s.start.points.push_back({0.0, 0.0, -5.0});
  BundleOptions options;
  options.fixed_poses = {0, 1};
  const BundleResult found = bundle_adjust(stereo_camera(), s.start, s.observations, options);
  EXPECT_EQ(found.bundle.points.back(), (Vec3{0.0, 0.0, -5.0}));
  EXPECT_EQ(found.bundle.poses[1].t, s.start.poses[1].t);
  EXPECT_NE(found.bundle.poses[2].t, s.start.poses[2].t);
}
