// SE(3) — the C++ mirror of python/tests/test_se3.py. The golden doubles are the same
// constants, compared bit for bit.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/geometry.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"

using namespace slam::core;

namespace {

Vec3 random_vec(Rng& rng, double scale) {
  double x = rng.gaussian(0.0, scale), y = rng.gaussian(0.0, scale);
  return {x, y, rng.gaussian(0.0, scale)};
}

template <class Values>
void expect_near(const Values& a, const Values& b, double tol) {
  for (size_t k = 0; k < a.size(); ++k) EXPECT_NEAR(a[k], b[k], tol) << "entry " << k;
}

void expect_near(const Pose3& a, const Pose3& b, double tol) {
  expect_near(a.r, b.r, tol);
  expect_near(a.t, b.t, tol);
}

}  // namespace

TEST(Se3, GoldenValues) {
  Pose3 a = from_degrees({1.0, -2.0, 0.5, 10.0, -20.0, 130.0});
  Pose3 c = compose(a, se3_exp({0.3, -0.2, 0.1}, {0.5, 0.25, -1.0}));
  auto [rho, phi] = se3_log(c);
  EXPECT_EQ(c.t, (Vec3{0x1.2138181e540bbp+0, -0x1.abae675a8e332p+0, 0x1.023ca435cd9bdp-1}));
  EXPECT_EQ(rho, (Vec3{-0x1.93a501319bee9p-2, -0x1.fd627987d68a1p+0, 0x1.160b99a7df09ep+0}));
  EXPECT_EQ(phi, (Vec3{0x1.51d7f50a01291p-2, 0x1.921a3e709e133p-1, 0x1.4b8ddcb002473p+0}));
  Pose3 small = se3_exp({1.0, 2.0, 3.0}, {0.01, -0.02, 0.03});
  EXPECT_EQ(small.t, (Vec3{0x1.e1371f56c621cp-1, 0x1.ffd44ff8e4fb4p+0, 0x1.82822d6111265p+1}));
  EXPECT_EQ(se3_log(small).first, (Vec3{0x1.fffffffffffffp-1, 0x1.0p+1, 0x1.8p+1}));
  EXPECT_EQ(to_quaternion(a.r), (Quaternion{0x1.8b5fd082c1eacp-3, 0x1.32db52a525cccp-8,
                                            0x1.ca840a8a03e45p-1, 0x1.9a84e1854f5c1p-2}));
}

TEST(Se3, GroupLaws) {
  Rng rng(1);
  for (int k = 0; k < 50; ++k) {
    Vec3 rho_a = random_vec(rng, 2.0), phi_a = random_vec(rng, 1.0);
    Vec3 rho_b = random_vec(rng, 2.0), phi_b = random_vec(rng, 1.0);
    Vec3 p = random_vec(rng, 3.0);
    Pose3 a = se3_exp(rho_a, phi_a), b = se3_exp(rho_b, phi_b);
    expect_near(compose(a, inverse(a)), Pose3{}, 1e-14);
    expect_near(act(compose(a, b), p), act(a, act(b, p)), 1e-13);
    expect_near(act_inverse(a, act(a, p)), p, 1e-13);
    expect_near(act(inverse(a), p), act_inverse(a, p), 1e-13);
  }
}

TEST(Se3, LogInvertsExpOnBothSidesOfTheSeriesThreshold) {
  for (double angle : {0.0, 1e-9, 1e-4, 0.09999, 0.1, 0.10001, 1.0, 3.0}) {
    Vec3 phi{2.0 / 7.0 * angle, -3.0 / 7.0 * angle, 6.0 / 7.0 * angle};
    Vec3 rho{0.4, -1.1, 0.8};
    auto [rho_back, phi_back] = se3_log(se3_exp(rho, phi));
    expect_near(phi_back, phi, 1e-14);
    expect_near(rho_back, rho, 1e-13);
  }
}

TEST(Se3, QuaternionRoundTripInEveryBranch) {
  for (const Vec3& phi : std::vector<Vec3>{{0.1, 0.2, 0.3}, {3.0, 0.2, 0.1}, {0.2, 3.0, 0.1},
                                          {0.1, -0.2, 3.0}, {0.1, 0.2, -3.0}, {0.0, -3.1, 0.3}}) {
    Rotation r = so3_exp(phi);
    Quaternion q = to_quaternion(r);
    EXPECT_GE(q[3], 0.0);
    expect_near(from_quaternion(q), r, 1e-14);
    expect_near(multiply(r, transpose(r)), kIdentity, 1e-14);
  }
}

TEST(Se3, ThePlanarPoseUndoesLift) {
  const Pose got = planar_pose(lift(Pose{1.5, -0.7, 2.9}));
  EXPECT_EQ(got.x, 1.5);
  EXPECT_EQ(got.y, -0.7);
  EXPECT_NEAR(got.theta, 2.9, 1e-15);
}

TEST(Se3, LiftAgreesWithPlanarComposition) {
  Pose p{1.0, 2.0, 0.7};
  Twist u{0.5, -0.3, 0.4};
  expect_near(compose(lift(p), lift(Pose{u.dx, u.dy, u.dtheta})), lift(pose_compose(p, u)), 1e-15);
}

TEST(Se3, JacobianDoublesSharedWithPython) {
  const Matrix near = se3_left_jacobian({1.0, 2.0, 3.0}, {0.1, -0.2, 0.3});
  const Matrix far = se3_left_jacobian_inverse({1.0, 2.0, 3.0}, {1.1, -0.2, 0.7});
  const Matrix ad = adjoint(from_degrees({1.0, -2.0, 0.5, 10.0, -20.0, 130.0}));
  EXPECT_EQ(near[0][4], -0x1.77af8a14bd58cp+0);
  EXPECT_EQ(near[2][5], 0x1.98c6d7765cfd2p-4);
  EXPECT_EQ(far[0][4], 0x1.ab7b11b093d44p+0);
  EXPECT_EQ(far[1][1], 0x1.b545a7c82168bp-1);
  EXPECT_EQ(ad[0][4], 0x1.a6f35ac1e41e0p-7);
}

TEST(Se3, LeftJacobianIsTheAdjointTimesTheRightOne) {
  const Vec3 rho{-0.7, 0.2, 1.5};
  for (const Vec3& phi : std::vector<Vec3>{{0.0, 0.0, 0.0}, {0.02, -0.09, 0.03}, {1.2, -2.0, 1.4}}) {
    const Matrix left = se3_left_jacobian(rho, phi);
    const Matrix right =
        se3_left_jacobian({-rho[0], -rho[1], -rho[2]}, {-phi[0], -phi[1], -phi[2]});
    const Matrix moved = matmul(adjoint(se3_exp(rho, phi)), right);
    const Matrix unit = matmul(se3_left_jacobian_inverse(rho, phi), left);
    for (size_t r = 0; r < 6; ++r) {
      for (size_t c = 0; c < 6; ++c) {
        EXPECT_NEAR(moved[r][c], left[r][c], 1e-14);
        EXPECT_NEAR(unit[r][c], r == c ? 1.0 : 0.0, 1e-14);
      }
    }
  }
}

TEST(Se3, InterpolationReachesBothEnds) {
  const Pose3 a = from_degrees({1.0, -2.0, 0.5, 10.0, -20.0, 130.0});
  const Pose3 b = from_degrees({0.0, 1.0, 1.5, -40.0, 30.0, -90.0});
  expect_near(interpolate(a, b, 0.0), a, 1e-14);
  expect_near(interpolate(a, b, 1.0), b, 1e-14);
}
