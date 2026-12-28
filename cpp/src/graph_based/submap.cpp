#include "slam/graph_based/submap.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/occupancy.hpp"

namespace slam::graph_based {

using namespace slam::core;

namespace {

// The Catmull-Rom spline through b (t = 0) and c (t = 1), and its derivative by t.
std::array<double, 2> cubic(double a, double b, double c, double d, double t) {
  const double k3 = 0.5 * ((3.0 * (b - c) + d) - a);
  const double k2 = 0.5 * (((2.0 * a - 5.0 * b) + 4.0 * c) - d);
  const double k1 = 0.5 * (c - a);
  return {b + t * (k1 + t * (k2 + t * k3)), k1 + t * (2.0 * k2 + t * (3.0 * k3))};
}

}  // namespace

double log_odds(double p) { return std::log(p / (1.0 - p)); }

Submap::Submap(int first, double resolution, double half_extent)
    : first_(first), resolution_(resolution) {
  const int cells = static_cast<int>(std::ceil(half_extent / resolution));
  size_ = 2 * cells;
  half_ = static_cast<double>(cells) * resolution;
  const size_t n = static_cast<size_t>(size_) * static_cast<size_t>(size_);
  log_odds_.assign(n, 0.0);
  known_.assign(n, 0);
  probability_.assign(n, kPMin);
}

Point Submap::cell_to_world(int row, int col) const {
  return {-half_ + (static_cast<double>(col) + 0.5) * resolution_,
          -half_ + (static_cast<double>(size_ - 1 - row) + 0.5) * resolution_};
}

Cell Submap::world_to_cell(double x, double y) const {
  return {size_ - 1 - static_cast<int>(std::floor((y + half_) / resolution_)),
          static_cast<int>(std::floor((x + half_) / resolution_))};
}

void Submap::insert(const Pose& pose, const std::vector<Point>& scan, double hit, double miss) {
  std::set<size_t> hits;
  std::set<size_t> passed;
  for (const Point& z : scan) {
    const std::vector<Cell> cells =
        cells_along(*this, Point{pose.x, pose.y}, robot_to_world(z, pose));
    for (size_t i = 0; i < cells.size(); ++i) {
      (i + 1 == cells.size() ? hits : passed).insert(index(cells[i].row, cells[i].col));
    }
  }
  for (size_t k : hits) add(k, hit);
  for (size_t k : passed) {
    if (hits.count(k) == 0) add(k, miss);
  }
  ++scans_;
}

void Submap::add(size_t k, double evidence) {
  double value = log_odds_[k] + evidence;
  value = std::min(log_odds(kPMax), std::max(log_odds(kPMin), value));
  log_odds_[k] = value;
  known_[k] = 1;
  probability_[k] = 1.0 - 1.0 / (1.0 + std::exp(value));
}

std::array<double, 3> Submap::smooth(double x, double y) const {
  const double u = (x + half_) / resolution_ - 0.5;
  const double v = static_cast<double>(size_) - (y + half_) / resolution_ - 0.5;
  const int col = static_cast<int>(std::floor(u));
  const int row = static_cast<int>(std::floor(v));
  const double fu = u - static_cast<double>(col);
  const double fv = v - static_cast<double>(row);
  std::array<double, 4> values{};
  std::array<double, 4> slopes{};
  for (int k = 0; k < 4; ++k) {
    const int r = row - 1 + k;
    const auto [value, slope] =
        cubic(at(r, col - 1), at(r, col), at(r, col + 1), at(r, col + 2), fu);
    values[static_cast<size_t>(k)] = value;
    slopes[static_cast<size_t>(k)] = slope;
  }
  const auto [value, dv] = cubic(values[0], values[1], values[2], values[3], fv);
  const double du = cubic(slopes[0], slopes[1], slopes[2], slopes[3], fv)[0];
  return {value, du / resolution_, -dv / resolution_};
}

Residual occupied_space_residual(const Submap& submap, const Point& z, const Matrix& information) {
  return {{0}, information, [&submap, z](const std::vector<Vector>& state) {
            const Vector& p = state[0];
            const double c = libm_cos(p[2]);
            const double s = libm_sin(p[2]);
            const double rx = c * z.x - s * z.y;
            const double ry = s * z.x + c * z.y;
            const auto [m, mx, my] = submap.smooth(p[0] + rx, p[1] + ry);
            return Evaluation{{1.0 - m}, {{{-mx, -my, mx * ry - my * rx}}}};
          }};
}

Pose match(const Submap& submap, const std::vector<Point>& scan, const Pose& guess,
           const Matrix& prior, double sigma) {
  const Matrix information{{1.0 / (sigma * sigma)}};
  std::vector<Residual> residuals{prior_residual(0, guess, prior)};
  for (const Point& z : scan) residuals.push_back(occupied_space_residual(submap, z, information));
  Options options;
  options.max_iterations = 20;
  options.step_tolerance = 1e-4;
  return to_pose(optimize({pose_variable(guess)}, residuals, options).state[0]);
}

}  // namespace slam::graph_based
