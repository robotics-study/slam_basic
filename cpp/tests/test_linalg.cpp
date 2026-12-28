// core/linalg tests - the C++ mirror of python/tests/test_linalg.py with the same pinned
// doubles.

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/linalg.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/se3.hpp"

using namespace slam::core;

namespace {

Matrix random_matrix(Rng& rng, int m, int n) {
  Matrix out = zeros(m, n);
  for (Vector& row : out) {
    for (double& x : row) x = rng.gaussian();
  }
  return out;
}

void expect_near(const Matrix& a, const Matrix& b, double tol) {
  ASSERT_EQ(a.size(), b.size());
  for (size_t r = 0; r < a.size(); ++r) {
    ASSERT_EQ(a[r].size(), b[r].size());
    for (size_t c = 0; c < a[r].size(); ++c) EXPECT_NEAR(a[r][c], b[r][c], tol) << r << "," << c;
  }
}

Matrix identity(size_t n) {
  Matrix out(n, Vector(n, 0.0));
  for (size_t i = 0; i < n; ++i) out[i][i] = 1.0;
  return out;
}

void check(const Matrix& a) {
  const Svd f = svd(a);
  const size_t k = std::min(a.size(), a[0].size());
  ASSERT_EQ(f.s.size(), a[0].size());
  for (size_t i = 1; i < f.s.size(); ++i) EXPECT_GE(f.s[i - 1], f.s[i]);
  expect_near(matmul(transposed(f.u), f.u), identity(k), 1e-14);
  expect_near(matmul(transposed(f.v), f.v), identity(a[0].size()), 1e-14);
  Matrix scaled = f.u;
  for (Vector& row : scaled) {
    for (size_t c = 0; c < k; ++c) row[c] *= f.s[c];
  }
  Matrix vt = transposed(f.v);
  vt.resize(k);
  expect_near(matmul(scaled, vt), a, 1e-13);
}

}  // namespace

TEST(Linalg, SvdReconstructsWithOrthonormalFactors) {
  Rng rng(3);
  for (auto [m, n] : std::vector<std::pair<int, int>>{{1, 1}, {3, 3}, {6, 4}, {4, 6}, {8, 9}, {30, 9}}) {
    check(random_matrix(rng, m, n));
  }
}

TEST(Linalg, SvdOfRankDeficientMatrices) {
  check(zeros(3, 3));
  check({{1.0, 2.0, 3.0}, {2.0, 4.0, 6.0}, {-1.0, -2.0, -3.0}});
  const Matrix e = rows3(multiply(skew({0.3, -0.5, 0.8}), so3_exp({0.4, -0.1, 0.7})));
  check(e);
  const Vector s = svd(e).s;
  EXPECT_NEAR(s[0], std::sqrt(0.98), 1e-15);
  EXPECT_NEAR(s[1], s[0], 1e-15);
  EXPECT_LT(s[2], 1e-15);
}

TEST(Linalg, NearestRotationIgnoresScaleAndExcludesReflections) {
  const Rotation r = so3_exp({0.3, -1.2, 0.4});
  Rotation scaled = r;
  for (double& x : scaled) x *= 3.0;
  const Rotation back = nearest_rotation(scaled);
  for (size_t k = 0; k < 9; ++k) EXPECT_NEAR(back[k], r[k], 1e-14);
  EXPECT_NEAR(determinant(nearest_rotation({1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -0.5})), 1.0,
              1e-15);
}

TEST(Linalg, CongruenceIsSymmetric) {
  Rng rng(2);
  const Matrix a = random_matrix(rng, 3, 4), half = random_matrix(rng, 4, 4);
  const Matrix p = matmul(half, transposed(half));
  const Matrix out = congruence(a, p);
  EXPECT_EQ(out, transposed(out));
  expect_near(out, matmul(matmul(a, p), transposed(a)), 1e-13);
}

TEST(Linalg, DoublesSharedWithPython) {
  const Svd f = svd({{1.0, 2.0, 0.5}, {-0.3, 0.7, 1.1}, {2.0, -1.0, 0.4}, {0.2, 0.9, -1.3}});
  EXPECT_EQ(f.s, (Vector{0x1.419fd39c71edap+1, 0x1.28b1d39bde012p+1, 0x1.bf594e462b0bep+0}));
  EXPECT_EQ(f.u[0], (Vector{0x1.a117941505762p-1, 0x1.c6b6ca2fa9fe4p-2, 0x1.e8361db26b785p-7}));
  EXPECT_EQ(f.v[2], (Vector{0x1.207239d06a593p-4, 0x1.49917963efe1ep-2, 0x1.e36a44df7b679p-1}));
  EXPECT_EQ(null_vector({{1.0, 2.0, 3.0, 4.0}, {0.5, -1.0, 2.0, 0.25}, {3.0, 1.0, -1.0, 2.0}}),
            (Vector{0x1.43d1362484912p-2, 0x1.43d1362484912p-1, 0x1.43d1362484912p-2,
                    -0x1.43d1362484910p-1}));
  // More rows than columns: the QR fold runs first.
  const Matrix a{{1.0, 2.0, 0.5}, {-0.3, 0.7, 1.1}, {2.0, -1.0, 0.4}, {0.2, 0.9, -1.3}};
  const Vector folded = singular_values(a);
  for (size_t k = 0; k < 3; ++k) EXPECT_NEAR(folded[k], f.s[k], 1e-14);
}
