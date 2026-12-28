#pragma once

// Nonlinear least squares over blocks of variables: Gauss-Newton and
// Levenberg-Marquardt on dense or sparse normal equations. The C++ mirror of
// python/slam/core/least_squares.py, operation for operation: every elimination is
// written out instead of calling a library decomposition, because the order of the
// floating-point operations is what makes the two languages agree bit for bit.
//
// Minimizes F(x) = sum_i w_i * e_i(x)^T Omega_i e_i(x). A variable carries its own
// retraction, and a Jacobian is taken with respect to the increment of that retraction
// at zero. Every step solves H d = -b with H = sum w J^T Omega J, b = sum w J^T Omega e.
// Nothing here knows about poses, landmarks or any estimator.

#include <functional>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace slam::core {

using Vector = std::vector<double>;
using Matrix = std::vector<Vector>;

enum class Method { GaussNewton, LevenbergMarquardt };
enum class Linear { Sparse, Dense };
enum class Damping { Diagonal, Identity };
enum class Status { Converged, MaxIterations, Singular, Diverged };

// A pivot below this fraction of the original diagonal entry is rounding noise of a
// singular matrix (a graph with a free gauge), not information.
inline constexpr double kPivotTolerance = 1e-12;
// Beyond this damping the step is zero to working precision.
inline constexpr double kLambdaMax = 1e16;

// weights(k, chi2) -> one scalar per residual, asked before the k-th linearization.
using WeightFn = std::function<Vector(int, const Vector&)>;

// The retraction of a vector space.
Vector add(const Vector& value, const Vector& delta);

// One block of unknowns. `dim` is the size of its increment, which differs from
// value.size() when the value is over-parametrized (a rotation matrix, for instance).
struct Variable {
  Vector value;
  int dim = 0;
  std::function<Vector(const Vector&, const Vector&)> retract = add;
  bool fixed = false;
};

struct Evaluation {
  Vector e;
  std::vector<Matrix> jacobians;  // de/ddelta (rows x dim), one per key
};

// One error term. `evaluate` receives the values of `keys` in that order.
struct Residual {
  std::vector<int> keys;
  Matrix information;
  std::function<Evaluation(const std::vector<Vector>&)> evaluate;
};

struct Options {
  Method method = Method::LevenbergMarquardt;
  Linear linear = Linear::Sparse;
  int max_iterations = 50;
  double step_tolerance = 1e-8;
  double lambda_init = 1e-4;
  double lambda_up = 10.0;
  double lambda_down = 10.0;
  Damping damping = Damping::Diagonal;
  std::optional<std::vector<int>> order;  // elimination order of the free variables
};

// One tried step. A rejected step leaves `state`, `cost` and `chi2` unchanged.
struct Iteration {
  std::vector<Vector> state;
  double cost = 0.0;  // sum w_i chi2_i at `state`, with the weights of this step
  double trial_cost = 0.0;
  Vector chi2;  // e^T Omega e per residual at `state`, unweighted
  Vector weights;
  double step_norm = 0.0;
  double lam = 0.0;
  bool accepted = false;
  int nnz = 0;  // scalar entries of the Cholesky factor
};

struct Result {
  std::vector<Vector> state;
  std::vector<Iteration> history;  // history[0] is the initial state
  Status status = Status::MaxIterations;
};

// --- dense linear algebra ---

Matrix zeros(int rows, int cols);

// Lower L with L L^T = a, or nullopt when a is not positive definite. Only the lower
// triangle of `a` is read. `reference` is the diagonal that pivots are compared with
// (null: the diagonal of `a`).
std::optional<Matrix> cholesky(const Matrix& a, const Vector* reference = nullptr);
Vector solve_lower(const Matrix& low, const Vector& rhs);             // L y = rhs
Vector solve_lower_transposed(const Matrix& low, const Vector& rhs);  // L^T x = rhs
Vector solve_cholesky(const Matrix& low, const Vector& rhs);          // L L^T x = rhs

// Reduce a (m x n, m >= n) to the n x n upper triangle R by reflections and apply the
// same reflections to b. Returns (R, Q^T b).
std::pair<Matrix, Vector> householder_qr(const Matrix& a, const Vector& b);
Vector solve_upper(const Matrix& upper, const Vector& rhs);  // R x = rhs

// --- normal equations ---

// H and b in blocks, indexed by variable. Fixed variables have no blocks.
struct System {
  std::vector<int> dims;
  std::vector<int> free;
  std::vector<Vector> b;
  std::map<std::pair<int, int>, Matrix> blocks;  // keys i <= j

  Matrix h(int i, int j) const;
  // Pairs i < j joined by a block, ascending.
  std::vector<std::pair<int, int>> pairs() const;
  // H and b as one matrix and one vector, variables arranged in `order`.
  std::pair<Matrix, Vector> dense(
      const std::optional<std::vector<int>>& order = std::nullopt) const;
};

// Linearize every residual at `state` and sum the normal equations. Null weights are 1.
System build_system(const std::vector<Variable>& variables, const std::vector<Residual>& residuals,
                    const std::vector<Vector>& state, const Vector* weights = nullptr);

// L of the permuted H. Column k belongs to variable order[k]; columns[k] lists the
// nonzero blocks below the diagonal as (row position, block), ascending.
struct BlockCholesky {
  std::vector<int> dims;
  std::vector<int> order;
  std::vector<Matrix> diagonal;
  std::vector<std::vector<std::pair<int, Matrix>>> columns;
  int nnz = 0;
  std::vector<std::pair<int, int>> fill;  // variable pairs i < j connected by elimination

  // Solve H x = rhs. Both sides are indexed by variable; fixed ones get zeros.
  std::vector<Vector> solve(const std::vector<Vector>& rhs) const;
  // Block (i, j) of the inverse of H.
  Matrix covariance(int i, int j) const;
};

// Eliminate the variables one at a time in `order`. Removing a variable connects all its
// remaining neighbours, which is where fill-in comes from. nullopt when H (plus the
// damping) is not positive definite.
std::optional<BlockCholesky> factorize(const System& system,
                                       const std::optional<std::vector<int>>& order = std::nullopt,
                                       double lam = 0.0, Damping damping = Damping::Diagonal);

// Iterate from the values stored in `variables`. Gauss-Newton takes every finite step.
// Levenberg-Marquardt takes a step only if it lowers the cost under the weights the step
// was computed with, and otherwise raises lambda and solves again without linearizing.
// Throws std::invalid_argument for an ill-formed problem, before iterating.
Result optimize(const std::vector<Variable>& variables, const std::vector<Residual>& residuals,
                const Options& options = {}, const WeightFn& weights = nullptr);

}  // namespace slam::core
