// foundations/motion_models tests - the C++ mirror of python/tests/test_motion_models.py:
// a density that integrates to one, Jacobians, wheel calibration and the same pinned doubles.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/foundations/motion_models.hpp"

namespace {

using namespace slam::core;
using namespace slam::foundations;

const Pose kStart{1.0, 2.0, 0.4};
const Velocity kArc{1.0, 0.8, 1.5};
const VelocityNoise kVelocityNoise{0.02, 0.01, 0.03, 0.05, 0.01, 0.01};
const Twist kStep{1.2, 0.5, 0.7};
const OdometryNoise kOdometryNoise{0.05, 0.01, 0.01, 0.02};
const Wheels kNominal{1.0, 1.0, 0.4};

double integral(const std::function<double(const Pose&)>& density, const Twist& centre,
                const Twist& spread) {
  const int n = 44;
  const auto at = [&](int q) { return 2.0 * (q + 0.5) / n - 1.0; };
  double total = 0.0;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      for (int k = 0; k < n; ++k) {
        total += density(pose_compose(kStart, {centre.dx + spread.dx * at(i),
                                               centre.dy + spread.dy * at(j),
                                               centre.dtheta + spread.dtheta * at(k)}));
      }
    }
  }
  return total * 8.0 * spread.dx * spread.dy * spread.dtheta / (1.0 * n * n * n);
}

void check_jacobian(const Matrix& jacobian, const std::function<Twist(const Vector&)>& motion,
                    const Vector& at) {
  const double h = 1e-6;
  for (int axis = 0; axis < 3; ++axis) {
    Vector up = at, down = at;
    up[axis] += h;
    down[axis] -= h;
    const Twist hi = motion(up), lo = motion(down);
    EXPECT_NEAR(jacobian[0][axis], (hi.dx - lo.dx) / (2.0 * h), 1e-8);
    EXPECT_NEAR(jacobian[1][axis], (hi.dy - lo.dy) / (2.0 * h), 1e-8);
    EXPECT_NEAR(jacobian[2][axis], (hi.dtheta - lo.dtheta) / (2.0 * h), 1e-8);
  }
}

struct Ends {
  Point cw, ccw;
  double worst() const { return std::max(std::hypot(cw.x, cw.y), std::hypot(ccw.x, ccw.y)); }
};

Ends ends(const Wheels& actual, const Wheels& believed, double side) {
  const Pose cw = square_path(actual, believed, side, true).back();
  const Pose ccw = square_path(actual, believed, side, false).back();
  return {{cw.x, cw.y}, {ccw.x, ccw.y}};
}

}  // namespace

TEST(MotionModels, DensitiesIntegrateToOne) {
  EXPECT_NEAR(integral([](const Pose& p) { return velocity_density(p, kStart, kArc, kVelocityNoise); },
                       velocity_motion(kArc), {1.1, 1.3, 1.9}),
              1.0, 5e-3);
  EXPECT_NEAR(integral([](const Pose& p) { return odometry_density(p, kStart, kStep, kOdometryNoise); },
                       kStep, {1.0, 1.0, 1.4}),
              1.0, 5e-3);
}

TEST(MotionModels, JacobiansMatchCentralDifferences) {
  for (const double w : {0.0, 1e-4, 0.0014, -0.8, 2.5}) {
    const Velocity u{1.3, w, 1.5};
    check_jacobian(
        velocity_jacobian(u),
        [&](const Vector& q) { return velocity_motion({q[0], q[1], u.dt}, q[2]); },
        {u.v, u.w, 0.0});
  }
  const Turns d = decompose(kStep);
  check_jacobian(
      turns_jacobian(d), [](const Vector& q) { return turns_motion({q[0], q[1], q[2]}); },
      {d.rot1, d.trans, d.rot2});
}

TEST(MotionModels, DrivingInReverseIsNotAHalfTurn) {
  const Turns back = decompose({-1.0, 0.1, 0.2});
  EXPECT_LT(back.trans, 0.0);
  EXPECT_LT(std::abs(back.rot1), 0.11);
  EXPECT_LT(decompose({-1.0, -0.1, 0.2}).trans, 0.0);
  EXPECT_EQ(decompose({0.0, 0.0, 0.7}).trans, 0.0);
  const Velocity reverse{-1.0, 0.8, 1.5};
  for (const double w : {0.8, -0.8}) {
    const Pose end = pose_compose(kStart, velocity_motion({-1.0, w, 1.5}));
    EXPECT_GT(velocity_density(end, kStart, reverse, kVelocityNoise), 0.0);
  }
}

TEST(MotionModels, DensityIsUnboundedWhereTheRobotDidNotMove) {
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(velocity_density(kStart, kStart, kArc, kVelocityNoise), inf);
  EXPECT_EQ(odometry_density(kStart, kStart, kStep, kOdometryNoise), inf);
}

TEST(MotionModels, CorrectWheelsCloseTheSquareAtAnyCommonDiameter) {
  for (const Wheels& w : {kNominal, Wheels{1.05, 1.05, 0.42}}) {
    EXPECT_NEAR(ends(w, kNominal, 4.0).worst(), 0.0, 1e-13);
  }
}

TEST(MotionModels, CalibrationRecoversTheWheels) {
  const Wheels actual{0.998, 1.002, 0.41};
  const Ends before = ends(actual, kNominal, 4.0);
  const Wheels once = calibrate(kNominal, 4.0, before.cw, before.ccw);
  const Ends after = ends(actual, once, 4.0);
  EXPECT_LT(after.worst(), before.worst() / 10.0);
  const Wheels twice = calibrate(once, 4.0, after.cw, after.ccw);
  EXPECT_NEAR(twice.base, actual.base, 1e-4 * actual.base);
  EXPECT_NEAR(twice.right / twice.left, actual.right / actual.left, 1e-5);
}

TEST(MotionModels, PinnedDoublesSharedWithPython) {
  Rng rng(7);
  const Pose a = sample_velocity(kStart, kArc, kVelocityNoise, rng);
  const Pose b = sample_odometry(kStart, kStep, kOdometryNoise, rng);
  const Matrix p = velocity_covariance(kArc, kVelocityNoise);
  const Matrix q = odometry_covariance(kStep, kOdometryNoise);
  const Wheels w = calibrate(kNominal, 4.0, {-0.31, -0.28}, {0.12, -0.14});
  const std::vector<double> got{
      a.x, a.y, a.theta, b.x, b.y, b.theta,
      velocity_density(a, kStart, kArc, kVelocityNoise),
      odometry_density(b, kStart, kStep, kOdometryNoise),
      p[0][0], p[0][1], p[1][2], q[0][0], q[0][1], q[1][2], w.left, w.right, w.base};
  const std::vector<double> pinned{
      2.3693728350674217, 3.045012849508489, 0.9044591186519223, 1.933081253342348,
      2.8046445073282897, 1.0833150251547634, 0.4598683830587282, 10.662807357616044,
      0.0732543730368756, -0.01167077346055009, 0.06986692681292672, 0.024816776788912337,
      -0.0070476648306096, 0.029631601691627485, 0.9986630980496547, 1.0013369019503453,
      0.4026434109275406};
  EXPECT_EQ(got, pinned);
}
