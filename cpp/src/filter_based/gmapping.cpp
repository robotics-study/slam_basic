#include "slam/filter_based/gmapping.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "slam/core/geometry.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/occupancy.hpp"
#include "slam/core/particles.hpp"

// Bit-identical mirror of the Python module: every multiply, add and divide rounds where
// the Python line rounds (-ffp-contract=off), and sin/cos go through core/libm.hpp.

namespace slam::filter_based {

using slam::core::Cell;
using slam::core::CellProb;
using slam::core::EstimateResult;
using slam::core::kPi;
using slam::core::Particle;
using slam::core::Point;
using slam::core::Pose;
using slam::core::pose_compose;
using slam::core::ScanGrid;
using slam::core::Step;
using slam::core::TraceRecorder;
using slam::core::Twist;

namespace {

constexpr int kHalf = 2;  // the lattice has 2·kHalf + 1 points per axis

// Python's index(max(w)): the first maximum.
size_t first_maximum(const std::vector<double>& w) {
  return static_cast<size_t>(std::max_element(w.begin(), w.end()) - w.begin());
}

double log_odds_of(const std::shared_ptr<const Tile>& tile, size_t k) {
  return tile == nullptr ? 0.0 : tile->log_odds[k];
}

}  // namespace

// --- map ---------------------------------------------------------------------

TileMap::TileMap(const ScanGrid& grid) : grid_(&grid), columns_((grid.width() + kTile - 1) / kTile) {
  const int rows = (grid.height() + kTile - 1) / kTile;
  tiles_.resize(static_cast<size_t>(rows * columns_));
}

std::pair<size_t, size_t> TileMap::index(int r, int c) const {
  return {static_cast<size_t>((r / kTile) * columns_ + c / kTile),
          static_cast<size_t>((r % kTile) * kTile + c % kTile)};
}

std::optional<Point> TileMap::surface(int r, int c) const {
  if (!grid_->in_bounds(r, c)) return std::nullopt;
  const auto [t, k] = index(r, c);
  const Tile* tile = tiles_[t].get();
  if (tile == nullptr || tile->log_odds[k] <= 0.0) return std::nullopt;
  const double n = static_cast<double>(tile->hits[k]);
  return Point{tile->sum_x[k] / n, tile->sum_y[k] / n};
}

TileMap TileMap::updated(const Pose& pose, const std::vector<Point>& scan, double logit) const {
  TileMap out = *this;
  std::vector<std::shared_ptr<Tile>> fresh(tiles_.size());
  for (const Point& z : scan) {
    const Point end = slam::core::robot_to_world(z, pose);
    const std::vector<Cell> cells =
        slam::core::cells_along(*grid_, Point{pose.x, pose.y}, end);
    for (size_t i = 0; i < cells.size(); ++i) {
      const auto [t, k] = index(cells[i].row, cells[i].col);
      if (fresh[t] == nullptr) {
        fresh[t] = tiles_[t] == nullptr ? std::make_shared<Tile>()
                                        : std::make_shared<Tile>(*tiles_[t]);
        out.tiles_[t] = fresh[t];
      }
      Tile& tile = *fresh[t];
      if (i + 1 < cells.size()) {
        tile.log_odds[k] -= logit;
      } else {
        tile.log_odds[k] += logit;
        tile.hits[k] += 1;
        tile.sum_x[k] += end.x;
        tile.sum_y[k] += end.y;
      }
    }
  }
  return out;
}

std::vector<CellProb> TileMap::changes(const TileMap& before) const {
  std::vector<CellProb> out;
  for (size_t t = 0; t < tiles_.size(); ++t) {
    if (tiles_[t] == before.tiles_[t]) continue;
    for (size_t k = 0; k < static_cast<size_t>(kTile * kTile); ++k) {
      const double a = log_odds_of(tiles_[t], k);
      if (a == log_odds_of(before.tiles_[t], k)) continue;
      const int tile = static_cast<int>(t);
      const int cell = static_cast<int>(k);
      out.push_back(CellProb{(tile / columns_) * kTile + cell / kTile,
                             (tile % columns_) * kTile + cell % kTile, a});
    }
  }
  std::sort(out.begin(), out.end(), [](const CellProb& a, const CellProb& b) {
    return a.row != b.row ? a.row < b.row : a.col < b.col;
  });
  return out;
}

// --- likelihood --------------------------------------------------------------

ScanLikelihood::ScanLikelihood(const TileMap& map, const std::vector<Point>& scan, double sigma)
    : map_(map),
      scan_(scan),
      cap_(map.grid().resolution() * map.grid().resolution()),
      scale_(-0.5 / (sigma * sigma)) {}

const std::vector<Segment>& ScanLikelihood::walls(const Cell& cell) {
  const long long key = static_cast<long long>(cell.row) * 1000003LL + cell.col;
  const auto [it, inserted] = near_.try_emplace(key);
  if (!inserted) return it->second;
  std::array<std::optional<Point>, 9> block;
  for (int k = 0; k < 9; ++k) {
    block[static_cast<size_t>(k)] = map_.surface(cell.row + k / 3 - 1, cell.col + k % 3 - 1);
  }
  std::array<bool, 9> joined{};
  for (size_t k = 0; k < 9; ++k) {
    const auto& p = block[k];
    if (!p) continue;
    const auto join = [&](size_t n) {
      if (!block[n]) return;
      const double dx = block[n]->x - p->x;
      const double dy = block[n]->y - p->y;
      it->second.push_back(Segment{p->x, p->y, dx, dy, dx * dx + dy * dy});
      joined[k] = joined[n] = true;
    };
    if (k % 3 < 2) join(k + 1);
    if (k < 6) join(k + 3);
    if (!joined[k]) it->second.push_back(Segment{p->x, p->y, 0.0, 0.0, 0.0});
  }
  return it->second;
}

std::pair<double, int> ScanLikelihood::at(const Pose& pose) {
  const double c = slam::core::libm_cos(pose.theta);
  const double s = slam::core::libm_sin(pose.theta);
  double total = 0.0;
  int matched = 0;
  for (const Point& z : scan_) {
    const double x = pose.x + (c * z.x - s * z.y);
    const double y = pose.y + (s * z.x + c * z.y);
    double best = cap_;
    for (const Segment& w : walls(map_.grid().world_to_cell(x, y))) {
      double ex = x - w.x;
      double ey = y - w.y;
      const double along = ex * w.dx + ey * w.dy;
      if (along > 0.0) {  // otherwise the first end of the segment is the closest point
        const double part = along < w.square ? along / w.square : 1.0;
        ex -= part * w.dx;
        ey -= part * w.dy;
      }
      const double d2 = ex * ex + ey * ey;
      if (d2 < best) best = d2;
    }
    total += best;
    if (best < cap_) matched += 1;
  }
  return {scale_ * total, matched};
}

// --- filter ------------------------------------------------------------------

GMapping::GMapping(slam::core::ParamSet params)
    : slam::core::Estimator(std::move(params)),
      m_(params_.get_int("n_particles")),
      threshold_(params_.get_float("resample_threshold")),
      sigma_xy_(params_.get_float("sigma_xy")),
      sigma_theta_(params_.get_float("sigma_theta")),
      sigma_hit_(params_.get_float("sigma_hit")),
      min_match_(params_.get_float("min_match")),
      improved_(params_.get_bool("improved_proposal")),
      search_xy_(params_.get_float("search_xy")),
      search_theta_(params_.get_float("search_theta")),
      halvings_(params_.get_int("search_halvings")),
      spacing_{params_.get_float("lattice_xy"), params_.get_float("lattice_xy"),
               params_.get_float("lattice_theta")},
      rng_(slam::core::substream(params_.get_int("seed"), slam::core::Stream::ESTIMATOR)) {
  const double p_hit = params_.get_float("p_hit");
  logit_ = std::log(p_hit / (1.0 - p_hit));
  // The lattice sums the motion model without its normalizer. The volume of a lattice cell
  // divided by the normalizer turns the sum into the integral, on the same scale as the
  // likelihood that weights a particle drawn from the motion model.
  const double volume = spacing_[0] * spacing_[1] * spacing_[2];
  const double spread = sigma_xy_ * sigma_xy_ * sigma_theta_;
  const double tau = 2.0 * kPi;
  log_volume_ = std::log(volume / (tau * std::sqrt(tau) * spread));
  const Pose start{params_.get_float("x0"), params_.get_float("y0"),
                   params_.get_float("theta_deg") * (kPi / 180.0)};
  particles_.assign(static_cast<size_t>(m_), start);
  w_.assign(static_cast<size_t>(m_), 1.0 / static_cast<double>(m_));
}

double GMapping::log_motion(const Pose& before, const Twist& u, const Pose& pose) const {
  const Twist d = slam::core::pose_minus(before, pose);
  const double ex = (d.dx - u.dx) / sigma_xy_;
  const double ey = (d.dy - u.dy) / sigma_xy_;
  const double et = slam::core::wrap(d.dtheta - u.dtheta) / sigma_theta_;
  return -0.5 * (ex * ex + ey * ey + et * et);
}

std::pair<Pose, int> GMapping::climb(const Pose& before, const Twist& u,
                                     ScanLikelihood& likelihood) const {
  Pose pose = pose_compose(before, u);
  const auto [start_fit, start_matched] = likelihood.at(pose);
  int matched = start_matched;
  double best = start_fit + log_motion(before, u, pose);
  double xy = search_xy_;
  double theta = search_theta_;
  for (int round = 0; round <= halvings_; ++round) {
    bool improved = true;
    while (improved) {
      improved = false;
      const Pose center = pose;
      const std::array<Twist, 6> moves{Twist{xy, 0.0, 0.0},     Twist{-xy, 0.0, 0.0},
                                       Twist{0.0, xy, 0.0},     Twist{0.0, -xy, 0.0},
                                       Twist{0.0, 0.0, theta},  Twist{0.0, 0.0, -theta}};
      for (const Twist& move : moves) {
        const Pose trial = pose_compose(center, move);
        const auto [fit, count] = likelihood.at(trial);
        const double value = fit + log_motion(before, u, trial);
        if (value > best) {
          best = value;
          pose = trial;
          matched = count;
          improved = true;
        }
      }
    }
    xy = 0.5 * xy;
    theta = 0.5 * theta;
  }
  return {pose, matched};
}

std::pair<Pose, double> GMapping::draw(const Pose& before, const Twist& u,
                                       ScanLikelihood& likelihood, const Triple& eps) const {
  if (improved_) {
    const auto [mode, matched] = climb(before, u, likelihood);
    if (static_cast<double>(matched) >= min_match_ * static_cast<double>(likelihood.beams())) {
      return improved_draw(before, u, likelihood, mode, eps);
    }
  }
  const Pose pose = pose_compose(before, Twist{u.dx + sigma_xy_ * eps[0], u.dy + sigma_xy_ * eps[1],
                                               u.dtheta + sigma_theta_ * eps[2]});
  return {pose, likelihood.at(pose).first};
}

std::pair<Pose, double> GMapping::improved_draw(const Pose& before, const Twist& u,
                                                ScanLikelihood& likelihood, const Pose& mode,
                                                const Triple& eps) const {
  std::vector<Triple> offsets;
  std::vector<double> logs;
  for (int i = -kHalf; i <= kHalf; ++i) {
    for (int j = -kHalf; j <= kHalf; ++j) {
      for (int k = -kHalf; k <= kHalf; ++k) {
        const Triple o{i * spacing_[0], j * spacing_[1], k * spacing_[2]};
        const Pose pose = pose_compose(mode, Twist{o[0], o[1], o[2]});
        offsets.push_back(o);
        logs.push_back(likelihood.at(pose).first + log_motion(before, u, pose));
      }
    }
  }
  const double top = *std::max_element(logs.begin(), logs.end());
  std::vector<double> q;
  for (const double v : logs) q.push_back(std::exp(v - top));
  double eta = 0.0;
  for (const double v : q) eta += v;
  Triple mean{};
  for (size_t n = 0; n < q.size(); ++n) {
    for (size_t a = 0; a < 3; ++a) mean[a] += q[n] * offsets[n][a];
  }
  for (double& v : mean) v = v / eta;
  slam::core::Matrix cov(3, slam::core::Vector(3, 0.0));
  for (size_t n = 0; n < q.size(); ++n) {
    const Triple& o = offsets[n];
    for (size_t a = 0; a < 3; ++a) {
      for (size_t b = 0; b < 3; ++b) cov[a][b] += q[n] * ((o[a] - mean[a]) * (o[b] - mean[b]));
    }
  }
  for (size_t a = 0; a < 3; ++a) {
    for (size_t b = 0; b < 3; ++b) cov[a][b] /= eta;
    // A lattice point stands for an interval of this width, so the variance within the
    // interval is added. It also keeps the covariance positive definite.
    cov[a][a] += spacing_[a] * spacing_[a] / 12.0;
  }
  const auto low = slam::core::cholesky(cov);
  if (!low) throw std::logic_error("gmapping: covariance of the proposal is not positive definite");
  const slam::core::Matrix& l = *low;
  const Twist drawn{mean[0] + l[0][0] * eps[0],
                    mean[1] + (l[1][0] * eps[0] + l[1][1] * eps[1]),
                    mean[2] + ((l[2][0] * eps[0] + l[2][1] * eps[1]) + l[2][2] * eps[2])};
  return {pose_compose(mode, drawn), top + std::log(eta) + log_volume_};
}

void GMapping::reweight(const std::vector<double>& log_factor) {
  std::vector<double> logs(w_.size());
  for (size_t i = 0; i < w_.size(); ++i) {
    logs[i] = w_[i] > 0.0 ? std::log(w_[i]) + log_factor[i]
                          : -std::numeric_limits<double>::infinity();
  }
  // Subtracting the maximum keeps exp from underflowing for all particles at once.
  const double top = *std::max_element(logs.begin(), logs.end());
  double total = 0.0;
  for (size_t i = 0; i < w_.size(); ++i) {
    w_[i] = std::exp(logs[i] - top);
    total += w_[i];
  }
  for (double& v : w_) v = v / total;
}

void GMapping::advance(const Twist& u, const std::vector<Point>& scan) {
  std::vector<double> log_factor(w_.size());
  for (size_t i = 0; i < w_.size(); ++i) {
    // Braced initializers are evaluated from left to right.
    const Triple eps{rng_.gaussian(), rng_.gaussian(), rng_.gaussian()};
    ScanLikelihood likelihood(maps_[i], scan, sigma_hit_);
    std::tie(particles_[i], log_factor[i]) = draw(particles_[i], u, likelihood, eps);
    maps_[i] = maps_[i].updated(particles_[i], scan, logit_);
  }
  reweight(log_factor);
}

std::optional<std::vector<int>> GMapping::resample() {
  if (slam::core::effective_sample_size(w_) >= threshold_ * static_cast<double>(m_)) {
    return std::nullopt;
  }
  std::vector<int> ancestors = slam::core::systematic(w_, rng_.uniform01());
  std::vector<Pose> particles;
  std::vector<TileMap> maps;
  for (const int a : ancestors) {
    particles.push_back(particles_[static_cast<size_t>(a)]);
    maps.push_back(maps_[static_cast<size_t>(a)]);
  }
  particles_ = std::move(particles);
  maps_ = std::move(maps);
  w_.assign(w_.size(), 1.0 / static_cast<double>(m_));
  return ancestors;
}

std::pair<int, int> GMapping::tile_counts() const {
  int total = 0;
  std::set<const Tile*> distinct;
  for (const TileMap& map : maps_) {
    for (const auto& tile : map.tiles()) {
      if (tile == nullptr) continue;
      total += 1;
      distinct.insert(tile.get());
    }
  }
  return {total, static_cast<int>(distinct.size())};
}

void GMapping::update(const Step& step, TraceRecorder* recorder) {
  const std::vector<Point> none;
  const std::vector<Point>& scan = step.has_scan ? step.scan : none;
  if (!step.has_odom) {
    reported_ = TileMap(*episode_->grid);
    maps_.assign(static_cast<size_t>(m_), reported_.updated(particles_[0], scan, logit_));
  } else {
    advance(step.odom, scan);
  }
  const auto deviation = slam::core::pose_statistics(particles_, w_).second;
  const size_t best = first_maximum(w_);
  const Pose pose = particles_[best];
  TileMap best_map = maps_[best];
  const std::optional<std::vector<int>> ancestors = resample();
  poses_.push_back(pose);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, pose, deviation);
    std::vector<Particle> cloud;
    for (size_t i = 0; i < w_.size(); ++i) {
      cloud.push_back(Particle{particles_[i].x, particles_[i].y, particles_[i].theta, w_[i]});
    }
    recorder->particles_updated(step.t, cloud, ancestors);
    recorder->map_updated(step.t, best_map.changes(reported_));
  }
  reported_ = std::move(best_map);
}

EstimateResult GMapping::finalize(TraceRecorder* /*recorder*/) {
  const ScanGrid& grid = *episode_->grid;
  EstimateResult result;
  result.poses = poses_;
  result.has_grid = true;
  result.grid.resolution = grid.resolution();
  result.grid.origin = grid.origin();
  result.grid.height = grid.height();
  result.grid.width = grid.width();
  result.grid.log_odds.assign(static_cast<size_t>(grid.height() * grid.width()), 0.0);
  for (const CellProb& c : reported_.changes(TileMap(grid))) {
    result.grid.log_odds[static_cast<size_t>(c.row * grid.width() + c.col)] = c.p;
  }
  return result;
}

}  // namespace slam::filter_based
