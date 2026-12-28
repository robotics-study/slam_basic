#include "slam/foundations/range_models.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/stats.hpp"

namespace slam::foundations {

using core::kPi;
using core::libm_cos;
using core::libm_sin;
using core::normal_cdf;
using core::Pose;
using core::ScanGrid;

namespace {

// EM divides by the readings assigned to a component. One reading that a component explains
// alone would drive sigma to 0 and the likelihood to infinity.
constexpr double kSigmaMin = 1e-3;
constexpr double kRateMin = 1e-6;
constexpr double kRateMax = 1e3;
constexpr double kInf = std::numeric_limits<double>::infinity();

// The maximizer of the weighted log-likelihood of the truncated exponential. Its derivative
// sum w (1/rate - r - e / (exp(rate e) - 1)) decreases in the rate.
double fit_rate(const std::vector<Reading>& readings,
                const std::vector<std::array<double, 4>>& shares) {
  double lo = kRateMin;
  double hi = kRateMax;
  for (int step = 0; step < 60; ++step) {
    const double rate = std::sqrt(lo * hi);
    double slope = 0.0;
    for (std::size_t i = 0; i < readings.size(); ++i) {
      const auto [r, e] = readings[i];
      const double w = shares[i][1];
      if (w > 0.0) {
        // expm1 overflows for a long, dense stretch, where the term is 0.
        const double rest = rate * e < 700.0 ? e / std::expm1(rate * e) : 0.0;
        slope += w * (1.0 / rate - r - rest);
      }
    }
    (slope > 0.0 ? lo : hi) = rate;
  }
  return std::sqrt(lo * hi);
}

// min over q of (p - q)^2 + f(q) for every p: the lower envelope of parabolas.
std::vector<double> squared_distances(const std::vector<double>& f) {
  const int n = static_cast<int>(f.size());
  std::vector<int> parabolas;
  std::vector<double> starts;  // starts[k]: where parabola k begins to be the lowest
  for (int q = 0; q < n; ++q) {
    if (f[q] == kInf) continue;
    double start = -kInf;
    while (!parabolas.empty()) {
      const int v = parabolas.back();
      start = ((f[q] + q * q) - (f[v] + v * v)) / (2.0 * (q - v));
      if (start > starts.back()) break;
      parabolas.pop_back();
      starts.pop_back();
    }
    parabolas.push_back(q);
    starts.push_back(start);
  }
  if (parabolas.empty()) return std::vector<double>(f.size(), kInf);
  std::vector<double> out;
  std::size_t k = 0;
  for (int p = 0; p < n; ++p) {
    while (k + 1 < starts.size() && starts[k + 1] < p) ++k;
    const int v = parabolas[k];
    out.push_back((p - v) * (p - v) + f[v]);
  }
  return out;
}

}  // namespace

// --- beam model ---

std::array<double, 4> beam_components(double r, double expected, const BeamModel& m) {
  if (r >= m.r_max) return {0.0, 0.0, m.maximum, 0.0};
  const double z = (r - expected) / m.sigma;
  const double inside =
      normal_cdf((m.r_max - expected) / m.sigma) - normal_cdf(-expected / m.sigma);
  const double hit = std::exp(-0.5 * z * z) / (std::sqrt(2.0 * kPi) * m.sigma * inside);
  double too_short = 0.0;
  if (r < expected) too_short = m.rate * std::exp(-m.rate * r) / -std::expm1(-m.rate * expected);
  return {m.hit * hit, m.short_ * too_short, 0.0, m.random / m.r_max};
}

double beam_density(double r, double expected, const BeamModel& m) {
  const auto [a, b, c, d] = beam_components(r, expected, m);
  return a + b + c + d;
}

double sample_range(double expected, const BeamModel& m, core::Rng& rng) {
  const double u = rng.uniform01();
  if (u < m.hit) {
    while (true) {
      const double r = rng.gaussian(expected, m.sigma);
      if (r >= 0.0 && r < m.r_max) return r;
    }
  }
  if (u < m.hit + m.short_) {
    return -std::log(1.0 + rng.uniform01() * std::expm1(-m.rate * expected)) / m.rate;
  }
  if (u < m.hit + m.short_ + m.maximum) return m.r_max;
  return m.r_max * rng.uniform01();
}

std::vector<Fit> fit_beam_model(const std::vector<Reading>& readings, const BeamModel& start,
                                int iterations) {
  std::vector<Fit> history;
  BeamModel model = start;
  for (int k = 0; k <= iterations; ++k) {
    double log_likelihood = 0.0;
    std::vector<std::array<double, 4>> shares;
    for (const auto& [r, e] : readings) {
      std::array<double, 4> parts = beam_components(r, e, model);
      const double total = parts[0] + parts[1] + parts[2] + parts[3];
      if (total <= 0.0) {
        throw std::invalid_argument("reading " + std::to_string(r) + " at expected range " +
                                    std::to_string(e) + " has zero density");
      }
      log_likelihood += std::log(total);
      for (double& part : parts) part /= total;
      shares.push_back(parts);
    }
    history.push_back({model, log_likelihood});
    std::array<double, 4> sums{};
    for (const auto& row : shares) {
      for (int i = 0; i < 4; ++i) sums[i] += row[i];
    }
    if (sums[0] > 0.0) {
      double square = 0.0;
      for (std::size_t i = 0; i < readings.size(); ++i) {
        const auto [r, e] = readings[i];
        square += shares[i][0] * (r - e) * (r - e);
      }
      model.sigma = std::max(std::sqrt(square / sums[0]), kSigmaMin);
    }
    if (sums[1] > 0.0) model.rate = fit_rate(readings, shares);
    const double n = static_cast<double>(readings.size());
    model.hit = sums[0] / n;
    model.short_ = sums[1] / n;
    model.maximum = sums[2] / n;
    model.random = sums[3] / n;
  }
  return history;
}

double expected_range(const ScanGrid& grid, const Pose& pose, double bearing, double r_max) {
  return core::raycast(grid, pose.x, pose.y, pose.theta + bearing, r_max).value_or(r_max);
}

double beam_log_likelihood(const ScanGrid& grid, const Pose& pose, const Scan& scan,
                           const BeamModel& m) {
  double total = 0.0;
  for (const auto& [bearing, r] : scan) {
    total += std::log(beam_density(r, expected_range(grid, pose, bearing, m.r_max), m));
  }
  return total;
}

// --- likelihood field ---

DistanceField distance_field(const ScanGrid& grid) {
  const int h = grid.height();
  const int w = grid.width();
  DistanceField rows;
  for (int r = 0; r < h; ++r) {
    std::vector<double> f;
    for (int c = 0; c < w; ++c) f.push_back(grid.occupied(r, c) ? 0.0 : kInf);
    rows.push_back(squared_distances(f));
  }
  DistanceField out = rows;
  for (int c = 0; c < w; ++c) {
    std::vector<double> column;
    for (int r = 0; r < h; ++r) column.push_back(rows[r][c]);
    const std::vector<double> squares = squared_distances(column);
    for (int r = 0; r < h; ++r) out[r][c] = grid.resolution() * std::sqrt(squares[r]);
  }
  return out;
}

double distance_at(const ScanGrid& grid, const DistanceField& field, double x, double y) {
  const auto [ox, oy] = grid.origin();
  const double res = grid.resolution();
  const double col = std::min(std::max((x - ox) / res - 0.5, 0.0), grid.width() - 1.0);
  const double row =
      std::min(std::max(grid.height() - 0.5 - (y - oy) / res, 0.0), grid.height() - 1.0);
  const int c = std::min(static_cast<int>(col), grid.width() - 2);
  const int r = std::min(static_cast<int>(row), grid.height() - 2);
  const double s = col - c;
  const double t = row - r;
  const double top = (1.0 - s) * field[r][c] + s * field[r][c + 1];
  const double bottom = (1.0 - s) * field[r + 1][c] + s * field[r + 1][c + 1];
  return std::max((1.0 - t) * top + t * bottom - 0.5 * res, 0.0);
}

double field_log_likelihood(const ScanGrid& grid, const DistanceField& field, const Pose& pose,
                            const Scan& scan, const FieldModel& m) {
  double total = 0.0;
  for (const auto& [bearing, r] : scan) {
    if (r >= m.r_max) continue;
    const double phi = pose.theta + bearing;
    const double x = pose.x + r * libm_cos(phi);
    const double y = pose.y + r * libm_sin(phi);
    const double z = distance_at(grid, field, x, y) / m.sigma;
    const double hit = std::exp(-0.5 * z * z) / (std::sqrt(2.0 * kPi) * m.sigma);
    total += std::log(m.hit * hit + m.random / m.r_max);
  }
  return total;
}

// --- scan correlation ---

double scan_correlation(const ScanGrid& grid, const Pose& pose, const Scan& scan, double r_max) {
  const int w = grid.width();
  std::vector<int> seen(static_cast<std::size_t>(w) * grid.height(), -1);
  const double half = 0.5 * grid.resolution();
  const auto mark = [&](double x, double y, int value) {
    const auto [r, c] = grid.world_to_cell(x, y);
    if (grid.in_bounds(r, c)) seen[r * w + c] = std::max(seen[r * w + c], value);
  };
  for (const auto& [bearing, reading] : scan) {
    const double phi = pose.theta + bearing;
    const double cos = libm_cos(phi);
    const double sin = libm_sin(phi);
    // Points every half cell, up to half a cell before the end point.
    const int count = static_cast<int>(reading / half);
    for (int k = 0; k < count; ++k) {
      mark(pose.x + k * half * cos, pose.y + k * half * sin, 0);
    }
    if (reading < r_max) {
      // The echo lies on the surface; half a cell further is inside the obstacle.
      mark(pose.x + (reading + half) * cos, pose.y + (reading + half) * sin, 1);
    }
  }
  long long n = 0;
  long long in_map = 0;
  long long in_scan = 0;
  long long both = 0;
  for (std::size_t i = 0; i < seen.size(); ++i) {
    if (seen[i] < 0) continue;
    const int cell = static_cast<int>(i);
    const bool occupied = grid.occupied(cell / w, cell % w);
    n += 1;
    in_map += occupied ? 1 : 0;
    in_scan += seen[i];
    both += occupied && seen[i] == 1 ? 1 : 0;
  }
  // n^2 times the covariance and the variances of two 0-1 variables: integers, no rounding.
  const long long spread = (in_map * (n - in_map)) * (in_scan * (n - in_scan));
  if (spread == 0) return 0.0;
  return static_cast<double>(n * both - in_map * in_scan) / std::sqrt(static_cast<double>(spread));
}

}  // namespace slam::foundations
