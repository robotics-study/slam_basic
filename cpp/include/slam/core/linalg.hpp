#pragma once

// Small dense matrix routines: products, singular value decomposition, null vectors.
// C++ mirror of python/slam/core/linalg.py, same operation order.
//
// The estimation problems of visual geometry end in a homogeneous system A x = 0 or in the
// nearest matrix with a prescribed structure, and both are read off a singular value
// decomposition. A library routine would not give the same doubles in Python and C++, so
// the decomposition is written out: one-sided Jacobi rotations (Hestenes, J. SIAM 6(1),
// 1958) use only +, -, *, / and sqrt, all of which IEEE 754 rounds identically everywhere.

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

Matrix transposed(const Matrix& a);
Matrix matmul(const Matrix& a, const Matrix& b);
// J P J^T, the covariance P seen through the Jacobian J. The upper triangle is computed
// and copied, so the result is symmetric.
Matrix congruence(const Matrix& j, const Matrix& p);
// A A^T for the matrix with the given rows, exactly symmetric.
Matrix gram_covariance(const Matrix& rows);
// Inverse of a symmetric positive definite matrix. Throws std::invalid_argument for others.
Matrix spd_inverse(const Matrix& a);

// The row-major 3x3 array as a list of rows, and back.
Matrix rows3(const Rotation& m);
Rotation flat3(const Matrix& m);
double determinant(const Rotation& m);

// a = u diag(s) v^T for an m x n matrix. `s` has n entries in descending order, `v` is
// n x n, and `u` is m x min(m, n). Singular vectors are the columns. Entries of `s` beyond
// the rank are rounding noise or zero, and their columns in `u` complete an orthonormal
// set.
struct Svd {
  Matrix u;
  Vector s;
  Matrix v;
};

Svd svd(const Matrix& a);

// Descending. Rows beyond the number of columns are first folded into a triangle, which
// keeps the cost of a long system linear in its rows.
Vector singular_values(const Matrix& a);
// The unit x that minimizes |a x|: the right singular vector of the smallest singular
// value. For a system with fewer rows than columns, one solution of a x = 0.
Vector null_vector(const Matrix& a);
// The right singular vectors of the k smallest singular values, smallest first.
Matrix null_space(const Matrix& a, size_t k);

// The rotation R that minimizes the Frobenius norm |R - m|: u diag(1, 1, d) v^T with
// d = det(u v^T), which excludes reflections.
Rotation nearest_rotation(const Rotation& m);

}  // namespace slam::core
