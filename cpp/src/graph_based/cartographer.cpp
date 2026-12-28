#include "slam/graph_based/cartographer.hpp"

#include <algorithm>

#include "slam/core/factors.hpp"
#include "slam/core/geometry.hpp"
#include "slam/core/occupancy.hpp"
#include "slam/core/robust_loss.hpp"

namespace slam::graph_based {

using namespace slam::core;

namespace {

Pose relative(const Pose& frame, const Pose& pose) {
  const Twist d = pose_minus(frame, pose);
  return {d.dx, d.dy, d.dtheta};
}

Pose placed(const Pose& frame, const Pose& pose) {
  return pose_compose(frame, Twist{pose.x, pose.y, pose.theta});
}

}  // namespace

Cartographer::Cartographer(ParamSet params)
    : Estimator(std::move(params)),
      start_{params_.get_float("x0"), params_.get_float("y0"),
             params_.get_float("theta_deg") * (kPi / 180.0)},
      prior_(pose_information(params_.get_float("sigma_xy"), params_.get_float("sigma_theta"))),
      match_sigma_(params_.get_float("match_sigma")),
      resolution_(params_.get_float("resolution")),
      half_extent_(params_.get_float("submap_half_extent")),
      submap_scans_(params_.get_int("submap_scans")),
      hit_(log_odds(params_.get_float("p_hit"))),
      miss_(log_odds(params_.get_float("p_miss"))),
      close_loops_(params_.get_bool("close_loops")),
      radius_(params_.get_float("loop_radius")),
      min_gap_(params_.get_int("loop_min_gap")),
      window_{params_.get_float("window_xy"), params_.get_float("window_theta"), resolution_},
      depth_(params_.get_int("branch_depth")),
      min_score_(params_.get_float("min_score")),
      huber_(params_.get_float("huber_threshold")),
      graph_(start_,
             pose_information(params_.get_float("submap_sigma_xy"),
                              params_.get_float("submap_sigma_theta")),
             pose_information(params_.get_float("loop_sigma_xy"),
                              params_.get_float("loop_sigma_theta"))) {
  options_.max_iterations = params_.get_int("max_iterations");
  options_.step_tolerance = params_.get_float("step_tolerance");
}

Pose Cartographer::localize(const Twist& odom, const Scan& scan) const {
  const Pose predicted = pose_compose(graph_.poses().back(), odom);
  const Submap& submap = active_.front();
  const Pose guess = relative(frame(submap), predicted);
  return placed(frame(submap), match(submap, scan, guess, prior_, match_sigma_));
}

void Cartographer::insert(int t, const Pose& pose, const Scan& scan) {
  if (active_.empty() || active_.back().scans() == submap_scans_) {
    active_.emplace_back(t, resolution_, half_extent_);
  }
  for (Submap& submap : active_) {
    submap.insert(relative(frame(submap), pose), scan, hit_, miss_);
  }
}

bool Cartographer::near(const Submap& submap, const Pose& pose) const {
  for (int k = submap.first(); k < submap.first() + submap.scans(); ++k) {
    const Pose& p = graph_.poses()[static_cast<size_t>(k)];
    if ((pose.x - p.x) * (pose.x - p.x) + (pose.y - p.y) * (pose.y - p.y) <= radius_ * radius_) {
      return true;
    }
  }
  return false;
}

void Cartographer::search_loops(int t, const Pose& pose, const Scan& scan,
                                TraceRecorder* recorder) {
  for (const auto& [submap, pyramid] : finished_) {
    // A submap that was left a moment ago says nothing about the drift.
    const int gap = t - (submap.first() + submap.scans() - 1);
    if (gap < min_gap_ || !near(submap, pose)) continue;
    const std::optional<Match> found =
        search(submap, pyramid, scan, relative(frame(submap), pose), window_, min_score_);
    if (!found) continue;
    matches_.push_back(*found);
    const Pose refined = match(submap, scan, found->pose, prior_, match_sigma_);
    graph_.add_loop(submap.first(), t, Twist{refined.x, refined.y, refined.theta}, recorder);
  }
}

void Cartographer::update(const Step& step, TraceRecorder* recorder) {
  const ScanGrid& grid = *episode_->grid;
  if (!step.has_odom) map_.assign(static_cast<size_t>(grid.height() * grid.width()), 0.0);
  const Pose pose = step.has_odom ? localize(step.odom, step.scan) : start_;
  graph_.add_node(pose);
  scans_.push_back(step.scan);
  insert(step.t, pose, step.scan);
  const std::vector<CellProb> touched = add_scan(map_, grid, pose, step.scan, hit_);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, pose);
    recorder->map_updated(step.t, touched);
  }
  for (const Submap& submap : active_) {
    if (submap.first() == step.t) continue;
    graph_.add_edge(submap.first(), step.t, pose_minus(frame(submap), pose), recorder);
  }
  if (close_loops_) search_loops(step.t, pose, step.scan, recorder);
  if (active_.front().scans() == 2 * submap_scans_) {
    ScorePyramid pyramid(active_.front(), depth_);
    finished_.emplace_back(std::move(active_.front()), std::move(pyramid));
    active_.erase(active_.begin());
  }
}

EstimateResult Cartographer::finalize(TraceRecorder* recorder) {
  const ScanGrid& grid = *episode_->grid;
  const auto weights = [this](int, const Vector& chi2) {
    Vector out;
    for (double c : chi2) out.push_back(huber(c, huber_));
    return out;
  };
  EstimateResult result;
  result.poses = graph_.solve_weighted(options_, weights, recorder);
  result.has_grid = true;
  result.grid.resolution = grid.resolution();
  result.grid.origin = grid.origin();
  result.grid.height = grid.height();
  result.grid.width = grid.width();
  std::vector<double>& field = result.grid.log_odds;
  field.assign(map_.size(), 0.0);
  for (size_t k = 0; k < scans_.size(); ++k) {
    add_scan(field, grid, result.poses[k], scans_[k], hit_);
  }
  if (recorder != nullptr) {
    std::vector<CellProb> changed;
    for (int r = 0; r < grid.height(); ++r) {
      for (int c = 0; c < grid.width(); ++c) {
        const size_t k = static_cast<size_t>(r * grid.width() + c);
        if (field[k] != map_[k]) changed.push_back({r, c, field[k]});
      }
    }
    recorder->map_updated(graph_.size() - 1, changed);
  }
  return result;
}

}  // namespace slam::graph_based
