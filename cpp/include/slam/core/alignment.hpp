#pragma once

#include <array>
#include <utility>
#include <vector>

#include "slam/core/kdtree.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Building blocks for the alignment of 3D point clouds: the shape of the neighborhood of a
// point, the normal equations of a rigid alignment, and their solution when the data do not
// determine every direction. Mirrors python/slam/core/alignment.py, which works on whole
// arrays; one element at a time gives the same doubles.
//
// A pose is updated on the left, T <- Exp(xi) T with xi = (rho, phi), so a transformed point y
// moves by rho + phi x y to first order: de/dxi = [I, -[y]_x] for the error e = y - q.

// Symmetric 3x3 matrix: xx, xy, xz, yy, yz, zz.
using Symmetric = std::array<double, 6>;

inline constexpr Symmetric kUnit{1.0, 0.0, 0.0, 1.0, 0.0, 1.0};

// The points mapped by the pose.
std::vector<Vec3> moved(const Pose3& pose, const std::vector<Vec3>& points);
// The elements `index` of `all`, in that order.
std::vector<Vec3> selected(const std::vector<Vec3>& all, const std::vector<int>& index);

// Mean and principal axes of a neighborhood. `values` are the eigenvalues of the covariance in
// descending order and `axes[k]` is the unit eigenvector of the k-th: the first is the
// direction of a line, the last the normal of a plane.
struct Shape {
  Vec3 mean{};
  Vec3 values{};
  std::array<Vec3, 3> axes{};
};

Shape shape(const std::vector<Vec3>& points, const std::vector<Neighbor>& neighbors);

// Eigenvalues, descending, and the eigenvectors, one per row (cyclic Jacobi rotations).
std::pair<Vec3, std::array<Vec3, 3>> symmetric_eigen(const Symmetric& m);
Symmetric outer(const Vec3& n);  // n n^T
Symmetric symmetric_inverse(const Symmetric& m);
double squared_error(const Vec3& e, const Symmetric& m);  // e^T M e
double length(const Vec3& v);

// H = sum w J^T M J and b = sum w J^T M e with J = [I, -[y]_x].
class NormalEquations {
 public:
  // `y` is the transformed point, `e` its error, `m` the information matrix of the error and
  // `w` its weight.
  void add(const Vec3& y, const Vec3& e, const Symmetric& m, double w);
  Matrix h() const;
  Vector b() const { return Vector(total_.begin() + 21, total_.end()); }

 private:
  std::array<double, 27> total_{};
};

// The step x of H x = -b inside the span of the eigenvectors of H whose eigenvalue exceeds
// `minimum`, and the number of those eigenvectors. Along the others the step is zero, so the
// pose keeps its initial value there (Zhang, Kaess & Singh, ICRA 2016).
std::pair<Vector, int> solve_determined(const Matrix& h, const Vector& b, double minimum = 0.0);

// Exp(x) of a step x = (rho, phi).
Pose3 step_pose(const Vector& x);
// The largest absolute component.
double largest(const Vector& x);

}  // namespace slam::core
