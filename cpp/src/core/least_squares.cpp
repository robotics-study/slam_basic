#include "slam/core/least_squares.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace slam::core {

namespace {

int size_of(const std::vector<Vector>& m) { return static_cast<int>(m.size()); }
int size_of(const Vector& v) { return static_cast<int>(v.size()); }

double damped(double value, double lam, Damping damping) {
  return damping == Damping::Diagonal ? value + lam * value : value + lam;
}

std::vector<int> checked_order(const System& system, const std::optional<std::vector<int>>& order) {
  if (!order) return system.free;
  std::vector<int> sorted = *order;
  std::sort(sorted.begin(), sorted.end());
  if (sorted != system.free) {
    throw std::invalid_argument("least squares: order must list every free variable once");
  }
  return *order;
}

std::vector<Evaluation> evaluate_all(const std::vector<Residual>& residuals,
                                     const std::vector<Vector>& state) {
  std::vector<Evaluation> out;
  out.reserve(residuals.size());
  for (const Residual& res : residuals) {
    std::vector<Vector> values;
    values.reserve(res.keys.size());
    for (int k : res.keys) values.push_back(state[k]);
    out.push_back(res.evaluate(values));
  }
  return out;
}

Vector chi2_of(const std::vector<Residual>& residuals, const std::vector<Evaluation>& evals) {
  Vector out;
  out.reserve(residuals.size());
  for (size_t i = 0; i < residuals.size(); ++i) {
    const Vector& e = evals[i].e;
    double s = 0.0;
    for (size_t r = 0; r < e.size(); ++r) {
      double oe = 0.0;
      for (size_t c = 0; c < e.size(); ++c) oe += residuals[i].information[r][c] * e[c];
      s += e[r] * oe;
    }
    out.push_back(s);
  }
  return out;
}

System assemble(const std::vector<Variable>& variables, const std::vector<Residual>& residuals,
                const std::vector<Evaluation>& evals, const Vector& weights) {
  System system;
  for (size_t i = 0; i < variables.size(); ++i) {
    system.dims.push_back(variables[i].dim);
    system.b.emplace_back(variables[i].dim, 0.0);
    if (!variables[i].fixed) system.free.push_back(static_cast<int>(i));
  }
  const std::vector<int>& dims = system.dims;
  for (int v : system.free) system.blocks[{v, v}] = zeros(dims[v], dims[v]);
  for (size_t n = 0; n < residuals.size(); ++n) {
    const Residual& res = residuals[n];
    const Vector& e = evals[n].e;
    const std::vector<Matrix>& jac = evals[n].jacobians;
    const double w = weights[n];
    const int rows = size_of(e);
    std::vector<size_t> active;
    for (size_t a = 0; a < res.keys.size(); ++a) {
      if (!variables[res.keys[a]].fixed) active.push_back(a);
    }
    for (size_t a : active) {
      const int i = res.keys[a];
      // O = Omega J_i, so that J_i^T Omega = O^T (Omega is symmetric).
      Matrix oj = zeros(rows, dims[i]);
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < dims[i]; ++c) {
          double s = 0.0;
          for (int k = 0; k < rows; ++k) s += res.information[r][k] * jac[a][k][c];
          oj[r][c] = s;
        }
      }
      for (int c = 0; c < dims[i]; ++c) {
        double s = 0.0;
        for (int r = 0; r < rows; ++r) s += oj[r][c] * e[r];
        system.b[i][c] += w * s;
      }
      for (size_t other : active) {
        const int j = res.keys[other];
        if (j < i) continue;
        auto [it, inserted] = system.blocks.try_emplace({i, j});
        if (inserted) it->second = zeros(dims[i], dims[j]);
        Matrix& block = it->second;
        for (int c = 0; c < dims[i]; ++c) {
          for (int d = 0; d < dims[j]; ++d) {
            double s = 0.0;
            for (int r = 0; r < rows; ++r) s += oj[r][c] * jac[other][r][d];
            block[c][d] += w * s;
          }
        }
      }
    }
  }
  return system;
}

void check_problem(const std::vector<Variable>& variables, const std::vector<Residual>& residuals) {
  for (const Residual& res : residuals) {
    if (std::set<int>(res.keys.begin(), res.keys.end()).size() != res.keys.size()) {
      throw std::invalid_argument("least squares: a residual must not repeat a variable");
    }
    for (int k : res.keys) {
      if (k < 0 || k >= static_cast<int>(variables.size())) {
        throw std::invalid_argument("least squares: residual refers to an unknown variable");
      }
    }
  }
}

void check_options(const Options& o) {
  if (o.max_iterations < 0 || !(o.step_tolerance > 0.0)) {
    throw std::invalid_argument(
        "least squares: max_iterations >= 0 and step_tolerance > 0 required");
  }
  if (!(o.lambda_init > 0.0 && o.lambda_up > 1.0 && o.lambda_down >= 1.0)) {
    throw std::invalid_argument(
        "least squares: lambda_init > 0, lambda_up > 1 and lambda_down >= 1 required");
  }
}

double weighted(const Vector& weights, const Vector& chi2) {
  double s = 0.0;
  for (size_t i = 0; i < chi2.size(); ++i) s += weights[i] * chi2[i];
  return s;
}

Vector weights_at(const WeightFn& weights, int k, const Vector& chi2) {
  if (!weights) return Vector(chi2.size(), 1.0);
  Vector w = weights(k, chi2);
  if (w.size() != chi2.size()) {
    throw std::invalid_argument("least squares: weights must return one value per residual");
  }
  return w;
}

// The increment of every variable and the size of the factor.
std::optional<std::pair<std::vector<Vector>, int>> solve_step(const System& system,
                                                              const Options& options, double lam) {
  if (options.linear == Linear::Sparse) {
    const std::optional<BlockCholesky> factor =
        factorize(system, options.order, lam, options.damping);
    if (!factor) return std::nullopt;
    std::vector<Vector> rhs = system.b;
    for (Vector& block : rhs) {
      for (double& x : block) x = -x;
    }
    return std::make_pair(factor->solve(rhs), factor->nnz);
  }
  const std::vector<int> order = checked_order(system, options.order);
  auto [h, b] = system.dense(order);
  const int n = size_of(h);
  for (int r = 0; r < n; ++r) h[r][r] = damped(h[r][r], lam, options.damping);
  const std::optional<Matrix> low = cholesky(h);
  if (!low) return std::nullopt;
  for (double& x : b) x = -x;
  const Vector flat = solve_cholesky(*low, b);
  std::vector<Vector> step;
  for (int d : system.dims) step.emplace_back(d, 0.0);
  int at = 0;
  for (int v : order) {
    for (int c = 0; c < system.dims[v]; ++c) step[v][c] = flat[at + c];
    at += system.dims[v];
  }
  return std::make_pair(step, n * (n + 1) / 2);
}

}  // namespace

Vector add(const Vector& value, const Vector& delta) {
  Vector out(value.size());
  for (size_t i = 0; i < value.size(); ++i) out[i] = value[i] + delta[i];
  return out;
}

Matrix zeros(int rows, int cols) { return Matrix(rows, Vector(cols, 0.0)); }

std::optional<Matrix> cholesky(const Matrix& a, const Vector* reference) {
  const int n = size_of(a);
  Matrix low = zeros(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = a[i][j];
      for (int k = 0; k < j; ++k) s -= low[i][k] * low[j][k];
      if (i == j) {
        const double scale = reference ? (*reference)[i] : a[i][i];
        if (!(s > kPivotTolerance * scale && s > 0.0)) return std::nullopt;
        low[i][i] = std::sqrt(s);
      } else {
        low[i][j] = s / low[j][j];
      }
    }
  }
  return low;
}

Vector solve_lower(const Matrix& low, const Vector& rhs) {
  const int n = size_of(low);
  Vector y(n);
  for (int i = 0; i < n; ++i) {
    double s = rhs[i];
    for (int k = 0; k < i; ++k) s -= low[i][k] * y[k];
    y[i] = s / low[i][i];
  }
  return y;
}

Vector solve_lower_transposed(const Matrix& low, const Vector& rhs) {
  const int n = size_of(low);
  Vector x(n, 0.0);
  for (int i = n - 1; i >= 0; --i) {
    double s = rhs[i];
    for (int k = i + 1; k < n; ++k) s -= low[k][i] * x[k];
    x[i] = s / low[i][i];
  }
  return x;
}

Vector solve_cholesky(const Matrix& low, const Vector& rhs) {
  return solve_lower_transposed(low, solve_lower(low, rhs));
}

std::pair<Matrix, Vector> householder_qr(const Matrix& a, const Vector& b) {
  const int m = size_of(a);
  const int n = size_of(a[0]);
  Matrix r = a;
  Vector qtb = b;
  for (int k = 0; k < n; ++k) {
    double s = 0.0;
    for (int i = k; i < m; ++i) s += r[i][k] * r[i][k];
    const double norm = std::sqrt(s);
    if (norm == 0.0) continue;
    // The sign avoids subtracting nearly equal numbers in v[0].
    const double alpha = r[k][k] >= 0.0 ? -norm : norm;
    Vector v;
    for (int i = k; i < m; ++i) v.push_back(r[i][k]);
    v[0] -= alpha;
    double vv = 0.0;
    for (double x : v) vv += x * x;
    for (int j = k; j < n; ++j) {
      double dot = 0.0;
      for (int i = k; i < m; ++i) dot += v[i - k] * r[i][j];
      const double f = 2.0 * dot / vv;
      for (int i = k; i < m; ++i) r[i][j] -= f * v[i - k];
    }
    double dot = 0.0;
    for (int i = k; i < m; ++i) dot += v[i - k] * qtb[i];
    const double f = 2.0 * dot / vv;
    for (int i = k; i < m; ++i) qtb[i] -= f * v[i - k];
  }
  Matrix upper = zeros(n, n);
  for (int i = 0; i < n; ++i) {
    for (int j = i; j < n; ++j) upper[i][j] = r[i][j];
  }
  return {upper, qtb};
}

Vector solve_upper(const Matrix& upper, const Vector& rhs) {
  const int n = size_of(upper);
  Vector x(n, 0.0);
  for (int i = n - 1; i >= 0; --i) {
    double s = rhs[i];
    for (int k = i + 1; k < n; ++k) s -= upper[i][k] * x[k];
    x[i] = s / upper[i][i];
  }
  return x;
}

Matrix System::h(int i, int j) const {
  const auto it = blocks.find(i <= j ? std::make_pair(i, j) : std::make_pair(j, i));
  if (it == blocks.end()) return zeros(dims[i], dims[j]);
  if (i <= j) return it->second;
  Matrix out = zeros(dims[i], dims[j]);
  for (int r = 0; r < dims[i]; ++r) {
    for (int c = 0; c < dims[j]; ++c) out[r][c] = it->second[c][r];
  }
  return out;
}

std::vector<std::pair<int, int>> System::pairs() const {
  std::vector<std::pair<int, int>> out;
  for (const auto& [key, block] : blocks) {
    if (key.first < key.second) out.push_back(key);
  }
  return out;
}

std::pair<Matrix, Vector> System::dense(const std::optional<std::vector<int>>& order) const {
  const std::vector<int> arranged = checked_order(*this, order);
  std::vector<int> offset(dims.size(), 0);
  int size = 0;
  for (int v : arranged) {
    offset[v] = size;
    size += dims[v];
  }
  Matrix out = zeros(size, size);
  Vector rhs(size, 0.0);
  for (int v : arranged) {
    for (int r = 0; r < dims[v]; ++r) rhs[offset[v] + r] = b[v][r];
  }
  for (const auto& [key, block] : blocks) {
    const auto [i, j] = key;
    for (int r = 0; r < dims[i]; ++r) {
      for (int c = 0; c < dims[j]; ++c) {
        out[offset[i] + r][offset[j] + c] = block[r][c];
        if (i != j) out[offset[j] + c][offset[i] + r] = block[r][c];
      }
    }
  }
  return {out, rhs};
}

System build_system(const std::vector<Variable>& variables, const std::vector<Residual>& residuals,
                    const std::vector<Vector>& state, const Vector* weights) {
  check_problem(variables, residuals);
  const Vector w = weights ? *weights : Vector(residuals.size(), 1.0);
  return assemble(variables, residuals, evaluate_all(residuals, state), w);
}

std::vector<Vector> BlockCholesky::solve(const std::vector<Vector>& rhs) const {
  const int n = static_cast<int>(order.size());
  std::vector<Vector> y;
  for (int v : order) y.push_back(rhs[v]);
  for (int k = 0; k < n; ++k) {
    y[k] = solve_lower(diagonal[k], y[k]);
    for (const auto& [row, block] : columns[k]) {
      for (size_t r = 0; r < block.size(); ++r) {
        double s = 0.0;
        for (size_t c = 0; c < y[k].size(); ++c) s += block[r][c] * y[k][c];
        y[row][r] -= s;
      }
    }
  }
  for (int k = n - 1; k >= 0; --k) {
    for (const auto& [row, block] : columns[k]) {
      for (size_t c = 0; c < y[k].size(); ++c) {
        double s = 0.0;
        for (size_t r = 0; r < block.size(); ++r) s += block[r][c] * y[row][r];
        y[k][c] -= s;
      }
    }
    y[k] = solve_lower_transposed(diagonal[k], y[k]);
  }
  std::vector<Vector> out;
  for (int d : dims) out.emplace_back(d, 0.0);
  for (int k = 0; k < n; ++k) out[order[k]] = y[k];
  return out;
}

Matrix BlockCholesky::covariance(int i, int j) const {
  Matrix out = zeros(dims[i], dims[j]);
  for (int c = 0; c < dims[j]; ++c) {
    std::vector<Vector> rhs;
    for (int d : dims) rhs.emplace_back(d, 0.0);
    rhs[j][c] = 1.0;
    const Vector x = solve(rhs)[i];
    for (int r = 0; r < dims[i]; ++r) out[r][c] = x[r];
  }
  return out;
}

std::optional<BlockCholesky> factorize(const System& system,
                                       const std::optional<std::vector<int>>& order, double lam,
                                       Damping damping) {
  BlockCholesky out;
  out.dims = system.dims;
  out.order = checked_order(system, order);
  const std::vector<int>& dims = out.dims;
  const int n = static_cast<int>(out.order.size());
  std::vector<int> position(dims.size(), -1);
  for (int k = 0; k < n; ++k) position[out.order[k]] = k;
  std::vector<std::map<int, Matrix>> work(n);
  std::vector<Vector> reference;
  for (int v : out.order) {
    Matrix block = system.h(v, v);
    Vector diag;
    for (int r = 0; r < dims[v]; ++r) {
      block[r][r] = damped(block[r][r], lam, damping);
      diag.push_back(block[r][r]);
    }
    out.diagonal.push_back(std::move(block));
    reference.push_back(std::move(diag));
  }
  for (const auto& [i, j] : system.pairs()) {
    const bool forward = position[i] < position[j];
    const int col = forward ? i : j;
    const int row = forward ? j : i;
    work[position[col]][position[row]] = system.h(row, col);
  }

  for (int k = 0; k < n; ++k) {
    const int dim = dims[out.order[k]];
    std::optional<Matrix> low = cholesky(out.diagonal[k], &reference[k]);
    if (!low) return std::nullopt;
    out.diagonal[k] = std::move(*low);
    out.nnz += dim * (dim + 1) / 2;
    // L_ik = A_ik L_kk^-T is a forward substitution on each row of A_ik.
    std::vector<std::pair<int, Matrix>> column;
    for (const auto& [row, block] : work[k]) {
      Matrix solved;
      for (const Vector& r : block) solved.push_back(solve_lower(out.diagonal[k], r));
      column.emplace_back(row, std::move(solved));
    }
    for (size_t a = 0; a < column.size(); ++a) {
      const auto& [row_a, block_a] = column[a];
      out.nnz += size_of(block_a) * dim;
      for (size_t b = a; b < column.size(); ++b) {
        const auto& [row_b, block_b] = column[b];
        Matrix* target = &out.diagonal[row_a];
        if (row_a != row_b) {
          auto [it, inserted] = work[row_a].try_emplace(row_b);
          if (inserted) {
            it->second = zeros(size_of(block_b), size_of(block_a));
            out.fill.push_back(std::minmax({out.order[row_a], out.order[row_b]}));
          }
          target = &it->second;
        }
        for (int r = 0; r < size_of(block_b); ++r) {
          for (int c = 0; c < size_of(block_a); ++c) {
            double s = 0.0;
            for (int m = 0; m < dim; ++m) s += block_b[r][m] * block_a[c][m];
            (*target)[r][c] -= s;
          }
        }
      }
    }
    out.columns.push_back(std::move(column));
  }
  return out;
}

Result optimize(const std::vector<Variable>& variables, const std::vector<Residual>& residuals,
                const Options& options, const WeightFn& weights) {
  check_options(options);
  check_problem(variables, residuals);
  const bool lm = options.method == Method::LevenbergMarquardt;

  std::vector<Vector> state;
  for (const Variable& v : variables) state.push_back(v.value);
  std::vector<Evaluation> evals = evaluate_all(residuals, state);
  Vector chi2 = chi2_of(residuals, evals);
  int linearizations = 0;
  Vector w = weights_at(weights, linearizations, chi2);
  double cost = weighted(w, chi2);
  double lam = lm ? options.lambda_init : 0.0;
  std::vector<Iteration> history{{state, cost, cost, chi2, w, 0.0, lam, true, 0}};
  System system = assemble(variables, residuals, evals, w);

  for (int it = 0; it < options.max_iterations; ++it) {
    const auto solved = solve_step(system, options, lam);
    if (!solved) {
      lam *= options.lambda_up;
      if (!lm || lam > kLambdaMax) return {state, history, Status::Singular};
      continue;
    }
    const auto& [step, nnz] = *solved;
    double s = 0.0;
    for (const Vector& block : step) {
      for (double x : block) s += x * x;
    }
    const double step_norm = std::sqrt(s);
    if (!std::isfinite(step_norm)) return {state, history, Status::Diverged};

    std::vector<Vector> trial;
    for (size_t i = 0; i < variables.size(); ++i) {
      trial.push_back(variables[i].fixed ? state[i] : variables[i].retract(state[i], step[i]));
    }
    evals = evaluate_all(residuals, trial);
    const Vector trial_chi2 = chi2_of(residuals, evals);
    const double trial_cost = weighted(w, trial_chi2);
    const bool finite = std::isfinite(trial_cost);
    const bool accepted = finite && (!lm || trial_cost < cost);
    if (accepted) {
      state = trial;
      chi2 = trial_chi2;
      cost = trial_cost;
    }
    history.push_back({state, cost, trial_cost, chi2, w, step_norm, lam, accepted, nnz});
    if (!lm && !finite) return {state, history, Status::Diverged};
    if (step_norm < options.step_tolerance) return {state, history, Status::Converged};
    if (!accepted) {
      lam *= options.lambda_up;
      if (lam > kLambdaMax) return {state, history, Status::Diverged};
      continue;
    }
    if (lm) lam /= options.lambda_down;
    ++linearizations;
    w = weights_at(weights, linearizations, chi2);
    cost = weighted(w, chi2);
    system = assemble(variables, residuals, evals, w);
  }
  return {state, history, Status::MaxIterations};
}

}  // namespace slam::core
