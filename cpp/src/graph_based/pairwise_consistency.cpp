#include "slam/graph_based/pairwise_consistency.hpp"

#include <algorithm>
#include <limits>
#include <utility>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"

namespace slam::graph_based {

using namespace slam::core;

namespace {

constexpr Pose kOrigin{0.0, 0.0, 0.0};

// J C J'.
Matrix propagate(const Matrix& jacobian, const Matrix& covariance) {
  Matrix jc = zeros(3, 3);
  for (size_t r = 0; r < 3; ++r) {
    for (size_t c = 0; c < 3; ++c) {
      double s = 0.0;
      for (size_t k = 0; k < 3; ++k) s += jacobian[r][k] * covariance[k][c];
      jc[r][c] = s;
    }
  }
  Matrix out = zeros(3, 3);
  for (size_t r = 0; r < 3; ++r) {
    for (size_t c = 0; c < 3; ++c) {
      double s = 0.0;
      for (size_t k = 0; k < 3; ++k) s += jc[r][k] * jacobian[c][k];
      out[r][c] = s;
    }
  }
  return out;
}

class CliqueSearch {
 public:
  explicit CliqueSearch(const std::vector<std::vector<bool>>& adjacent) : adjacent_(adjacent) {}

  std::vector<int> run() {
    std::vector<int> all;
    for (int v = 0; v < static_cast<int>(adjacent_.size()); ++v) all.push_back(v);
    expand({}, all);
    std::sort(best_.begin(), best_.end());
    return best_;
  }

 private:
  bool joined(int a, int b) const {
    return adjacent_[static_cast<size_t>(a)][static_cast<size_t>(b)];
  }

  // (vertex, number of colors used up to it), colors ascending.
  std::vector<std::pair<int, int>> colored(const std::vector<int>& candidates) const {
    std::vector<std::pair<int, int>> out;
    std::vector<int> rest = candidates;
    int color = 0;
    while (!rest.empty()) {
      ++color;
      std::vector<int> members, later;
      for (int v : rest) {
        const bool clash =
            std::any_of(members.begin(), members.end(), [&](int u) { return joined(v, u); });
        (clash ? later : members).push_back(v);
      }
      for (int v : members) out.emplace_back(v, color);
      rest = std::move(later);
    }
    return out;
  }

  void expand(const std::vector<int>& clique, const std::vector<int>& candidates) {
    if (clique.size() > best_.size()) best_ = clique;
    const auto order = colored(candidates);
    std::vector<int> remaining = candidates;
    for (auto it = order.rbegin(); it != order.rend(); ++it) {
      const auto [v, color] = *it;
      if (clique.size() + static_cast<size_t>(color) <= best_.size()) return;
      remaining.erase(std::find(remaining.begin(), remaining.end(), v));
      std::vector<int> grown = clique;
      grown.push_back(v);
      std::vector<int> next;
      for (int u : remaining) {
        if (joined(v, u)) next.push_back(u);
      }
      expand(grown, next);
    }
  }

  const std::vector<std::vector<bool>>& adjacent_;
  std::vector<int> best_;
};

}  // namespace

Relative compound(const Relative& a, const Relative& b) {
  const double c = libm_cos(a.mean.theta);
  const double s = libm_sin(a.mean.theta);
  const double dx = b.mean.x;
  const double dy = b.mean.y;
  const Matrix left = propagate(
      {{1.0, 0.0, -s * dx - c * dy}, {0.0, 1.0, c * dx - s * dy}, {0.0, 0.0, 1.0}}, a.covariance);
  const Matrix right = propagate({{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}}, b.covariance);
  Relative out{pose_compose(a.mean, {dx, dy, b.mean.theta}), zeros(3, 3)};
  for (size_t r = 0; r < 3; ++r) {
    for (size_t k = 0; k < 3; ++k) out.covariance[r][k] = left[r][k] + right[r][k];
  }
  return out;
}

Relative inverse(const Relative& a) {
  const double c = libm_cos(a.mean.theta);
  const double s = libm_sin(a.mean.theta);
  const Twist d = pose_minus(a.mean, kOrigin);
  return {{d.dx, d.dy, d.dtheta},
          propagate({{-c, -s, d.dy}, {s, -c, -d.dx}, {0.0, 0.0, -1.0}}, a.covariance)};
}

Odometry::Odometry(const std::vector<Twist>& steps, const Matrix& covariance) {
  for (const Twist& u : steps) steps_.push_back({{u.dx, u.dy, u.dtheta}, covariance});
}

Relative Odometry::between(int i, int j) {
  if (i > j) return inverse(between(j, i));
  std::vector<Relative>& reached = from_[i];
  if (reached.empty()) reached.push_back({kOrigin, zeros(3, 3)});
  const size_t span = static_cast<size_t>(j - i);
  while (reached.size() <= span) {
    reached.push_back(
        compound(reached.back(), steps_[static_cast<size_t>(i) + reached.size() - 1]));
  }
  return reached[span];
}

double loop_error(const Loop& a, const Loop& b, Odometry& odometry, const Matrix& covariance) {
  const Relative za{pose_compose(kOrigin, a.d), covariance};
  const Relative zb{pose_compose(kOrigin, b.d), covariance};
  Relative around = compound(inverse(za), odometry.between(a.i, b.i));
  around = compound(compound(around, zb), odometry.between(b.j, a.j));
  const auto low = cholesky(around.covariance);
  if (!low) return std::numeric_limits<double>::infinity();
  double s = 0.0;
  for (double v : solve_lower(*low, {around.mean.x, around.mean.y, around.mean.theta})) s += v * v;
  return s;
}

std::vector<int> maximum_clique(const std::vector<std::vector<bool>>& adjacent) {
  return CliqueSearch(adjacent).run();
}

std::vector<int> consistent_set(const std::vector<Loop>& loops, Odometry& odometry,
                                const Matrix& covariance, double threshold) {
  const size_t n = loops.size();
  std::vector<std::vector<bool>> adjacent(n, std::vector<bool>(n, false));
  for (size_t a = 0; a < n; ++a) {
    for (size_t b = a + 1; b < n; ++b) {
      const bool ok = loop_error(loops[a], loops[b], odometry, covariance) <= threshold;
      adjacent[a][b] = ok;
      adjacent[b][a] = ok;
    }
  }
  return maximum_clique(adjacent);
}

}  // namespace slam::graph_based
