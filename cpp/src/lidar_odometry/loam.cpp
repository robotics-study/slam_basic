#include "slam/lidar_odometry/loam.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

#include "slam/core/deskew.hpp"
#include "slam/core/se3.hpp"

namespace slam::lidar_odometry {

using slam::core::KdTree;
using slam::core::Matrix;
using slam::core::Neighbor;
using slam::core::Pose3;
using slam::core::Symmetric;
using slam::core::Vec3;
using slam::core::Vector;

namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();
// tan^2 of 10 degrees: the slope up to which two returns above each other are ground.
constexpr double kGroundSlope = 0.031091204125763377;
// Rings that may hold the second point of a line or the third point of a plane.
constexpr int kRingReach = 2;

Vec3 minus(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

// The target nearest to `y` whose ring is `low` to `high` rings away from `ring[first]`.
int nearest_on_rings(const Vec3& y, const Cloud& targets, const std::vector<int>& ring, int first,
                     int low, int high) {
  int best = -1;
  double nearest = kInfinity;
  for (int i = 0; i < static_cast<int>(targets.size()); ++i) {
    const int apart = std::abs(ring[i] - ring[first]);
    if (apart < low || apart > high || i == first) continue;
    const Vec3 d = minus(y, targets[i]);
    const double square = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    if (square < nearest) {
      nearest = square;
      best = i;
    }
  }
  return best;
}

Vec3 divided(const Vec3& v, double by) { return {v[0] / by, v[1] / by, v[2] / by}; }

// Solve for the components `free` of the step; the others are zero.
std::pair<Vector, int> restricted(const Matrix& h, const Vector& b, const std::vector<int>& free,
                                  double minimum) {
  Matrix sub;
  Vector rhs;
  for (int r : free) {
    Vector row;
    for (int c : free) row.push_back(h[r][c]);
    sub.push_back(row);
    rhs.push_back(b[r]);
  }
  const auto [x, rank] = slam::core::solve_determined(sub, rhs, minimum);
  Vector out(6, 0.0);
  for (std::size_t k = 0; k < free.size(); ++k) out[free[k]] = x[k];
  return {out, rank};
}

// The pose after the step x, whose rotation is about the point `pivot`.
Pose3 moved_about(const Vec3& pivot, const Vector& x, const Pose3& pose) {
  const Pose3 step = slam::core::step_pose(x);
  const Vec3 t = slam::core::act(step, minus(pose.t, pivot));
  return {slam::core::multiply(step.r, pose.r),
          {t[0] + pivot[0], t[1] + pivot[1], t[2] + pivot[2]}};
}

// Components solved in one step, and the kinds of pairs used for them.
struct Stage {
  std::vector<int> free;
  bool lines, planes;
};

}  // namespace

std::vector<bool> ground_returns(const Cloud& points, const std::vector<int>& ring,
                                 const std::vector<int>& column, int rings) {
  std::vector<bool> out(points.size(), false);
  const int columns = column.empty() ? 0 : *std::max_element(column.begin(), column.end()) + 1;
  std::vector<int> at(static_cast<std::size_t>(columns * rings), -1);
  for (std::size_t i = 0; i < points.size(); ++i) {
    at[column[i] * rings + ring[i]] = static_cast<int>(i);
  }
  for (int c = 0; c < columns; ++c) {
    for (int r = 0; r + 1 < rings; ++r) {
      const int low = at[c * rings + r];
      const int high = at[c * rings + r + 1];
      if (low < 0 || high < 0 || points[high][2] >= 0.0) continue;
      const Vec3 d = minus(points[high], points[low]);
      if (d[2] * d[2] <= kGroundSlope * (d[0] * d[0] + d[1] * d[1])) out[low] = out[high] = true;
    }
  }
  return out;
}

std::vector<Pair> line_pairs(const Cloud& y, const std::vector<int>& ring, const KdTree& tree,
                             double d_max) {
  const Cloud& targets = tree.points();
  std::vector<Pair> out;
  for (std::size_t i = 0; i < y.size(); ++i) {
    const std::vector<Neighbor> found = tree.nearest(y[i], 1, d_max);
    if (found.empty()) continue;
    const int first = found[0].index;
    const int second = nearest_on_rings(y[i], targets, ring, first, 1, kRingReach);
    if (second < 0) continue;
    const Vec3 u = minus(targets[second], targets[first]);
    out.push_back({static_cast<int>(i), targets[first],
                   slam::core::line_projector(divided(u, slam::core::length(u)))});
  }
  return out;
}

std::vector<Pair> plane_pairs(const Cloud& y, const std::vector<int>& ring, const KdTree& tree,
                              double d_max) {
  const Cloud& targets = tree.points();
  std::vector<Pair> out;
  for (std::size_t i = 0; i < y.size(); ++i) {
    const std::vector<Neighbor> found = tree.nearest(y[i], 1, d_max);
    if (found.empty()) continue;
    const int first = found[0].index;
    const int second = nearest_on_rings(y[i], targets, ring, first, 0, 0);
    const int third = nearest_on_rings(y[i], targets, ring, first, 1, kRingReach);
    if (second < 0 || third < 0) continue;
    const Vec3 a = minus(targets[second], targets[first]);
    const Vec3 b = minus(targets[third], targets[first]);
    const Vec3 normal{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
                      a[0] * b[1] - a[1] * b[0]};
    const double size = slam::core::length(normal);
    if (!(size > 0.0)) continue;
    out.push_back({static_cast<int>(i), targets[first], slam::core::outer(divided(normal, size))});
  }
  return out;
}

Solution align(const Pose3& start, const Place& place, const FindPairs& pair,
               const std::array<std::vector<double>, 2>& share, const Solver& solver,
               bool two_steps) {
  static const std::vector<Stage> kAll{{{0, 1, 2, 3, 4, 5}, true, true}};
  // z, roll and pitch from the ground, then x, y and yaw from the edges.
  static const std::vector<Stage> kTwoSteps{{{2, 3, 4}, false, true}, {{0, 1, 5}, true, false}};
  Solution out;
  out.pose = start;
  out.information = slam::core::zeros(6, 6);
  for (const Stage& stage : two_steps ? kTwoSteps : kAll) {
    for (int it = 0; it < solver.max_iterations; ++it) {
      const Clouds clouds = place(out.pose);
      std::array<std::vector<Pair>, 2> found;
      if (stage.lines) found[0] = pair(clouds[0], true);
      if (stage.planes) found[1] = pair(clouds[1], false);
      out.pairs = {static_cast<int>(found[0].size()), static_cast<int>(found[1].size())};
      if (out.pairs[0] + out.pairs[1] < static_cast<int>(stage.free.size())) break;
      slam::core::NormalEquations equations;
      double total = 0.0;
      for (int kind = 0; kind < 2; ++kind) {
        const double scale = 1.0 / (solver.sigma[kind] * solver.sigma[kind]);
        for (const Pair& p : found[kind]) {
          const Vec3& y = clouds[kind][p.who];
          const Vec3 e = minus(y, p.q);
          const double near = 1.0 - scale * slam::core::squared_error(e, p.projector) /
                                        (solver.cutoff * solver.cutoff);
          // A point measured at the share s of the sweep moves by s xi when the motion changes
          // by xi, so its Jacobian is s J: H takes s^2, b takes s.
          const double s = share[kind][p.who];
          const double weight = scale * (near > 0.0 ? near * near : 0.0) * s * s;
          equations.add(minus(y, start.t), divided(e, s), p.projector, weight);
          total += weight;
        }
      }
      if (total == 0.0) break;
      out.poses.push_back(out.pose);
      const Matrix h = equations.h();
      const auto [x, rank] =
          restricted(h, equations.b(), stage.free, solver.min_information * total);
      out.rank = rank;
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) out.information[r][c] = h[r][c] / total;
      }
      out.pose = moved_about(start.t, x, out.pose);
      if (slam::core::largest(x) <= solver.eps) break;
    }
  }
  return out;
}

Loam::Loam(slam::core::ParamSet params)
    : Estimator(std::move(params)),
      lego_(params_.get_string("variant") == "lego_loam"),
      joint_(params_.get_string("distortion") == "joint"),
      window_(params_.get_int("window")),
      map_every_(params_.get_int("map_every")),
      threshold_(params_.get_float("curvature")),
      d_max_(params_.get_float("d_max")),
      voxel_{params_.get_float("voxel_edge"), params_.get_float("voxel_plane")} {
  odometry_solver_ = {{params_.get_float("sigma_edge"), params_.get_float("sigma_plane")},
                      params_.get_float("cutoff"),
                      params_.get_float("min_information_odometry"),
                      params_.get_float("eps"),
                      params_.get_int("max_iterations")};
  map_solver_ = odometry_solver_;
  map_solver_.min_information = params_.get_float("min_information_map");
}

void Loam::update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) {
  const slam::core::Episode& episode = *episode_;
  if (!lidar_) {
    lidar_.emplace(*episode.lidar, *episode.tick);
    period_ = static_cast<double>(episode.lidar->every) * *episode.tick;
    correction_ = episode.start->pose;
    odometry_ = {slam::core::kIdentity, {0.0, 0.0, 0.0}};
    motion_ = slam::core::first_motion(*episode.start, period_);
  }
  if (step.cloud) add(lidar_->decode(*step.cloud));
  const Pose3 pose3 = slam::core::compose(correction_, odometry_);
  const slam::core::Pose pose = slam::core::planar_pose(pose3);
  poses_.push_back(pose);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, pose);
    recorder->pose3_estimated(step.t, pose3);
  }
}

void Loam::add(const std::vector<slam::core::LidarPoint>& returns) {
  Cloud raw;
  std::vector<int> ring;
  std::vector<double> offset;
  for (const slam::core::LidarPoint& p : returns) {
    raw.push_back(p.point);
    ring.push_back(p.ring);
    offset.push_back(p.offset);
  }
  std::vector<bool> ground;
  if (lego_) {
    const std::vector<double>& all = lidar_->offsets();
    std::vector<int> column;
    for (double o : offset) {
      column.push_back(
          static_cast<int>(std::lower_bound(all.begin(), all.end(), o) - all.begin()));
    }
    ground = ground_returns(raw, ring, column, lidar_->config().rings);
  }
  const Features features =
      slam::core::extract(raw, ring, window_, threshold_, voxel_[1], lego_ ? &ground : nullptr);
  const Cloud points = slam::core::moved(lidar_->mount(), raw);
  if (previous_) motion_ = odometry(points, offset, features).pose;
  // The first sweep has no predecessor and keeps the motion of the start velocity.
  odometry_ = slam::core::compose(odometry_, motion_);
  const Cloud corrected =
      slam::core::deskew(points, offset, slam::core::constant_velocity(motion_, period_));
  Sweep sweep{KdTree(slam::core::selected(corrected, features.edge_targets)),
              KdTree(slam::core::selected(corrected, features.plane_targets)),
              {},
              {}};
  for (int i : features.edge_targets) sweep.edge_ring.push_back(ring[i]);
  for (int i : features.plane_targets) sweep.plane_ring.push_back(ring[i]);
  previous_ = std::move(sweep);
  if (sweeps_ % map_every_ == 0) mapping(corrected, features);
  ++sweeps_;
}

Solution Loam::odometry(const Cloud& points, const std::vector<double>& offset,
                        const Features& features) const {
  Clouds own;
  std::array<std::vector<double>, 2> times, share;
  const std::array<const std::vector<int>*, 2> rows{&features.edges, &features.planes};
  for (int kind = 0; kind < 2; ++kind) {
    own[kind] = slam::core::selected(points, *rows[kind]);
    for (int i : *rows[kind]) {
      times[kind].push_back(offset[i]);
      share[kind].push_back(joint_ ? 1.0 + offset[i] / period_ : 1.0);
    }
  }
  const Place place = [&](const Pose3& motion) {
    const slam::core::PoseAt pose_at =
        slam::core::constant_velocity(joint_ ? motion : motion_, period_);
    return Clouds{slam::core::moved(motion, slam::core::deskew(own[0], times[0], pose_at)),
                  slam::core::moved(motion, slam::core::deskew(own[1], times[1], pose_at))};
  };
  const FindPairs pair = [&](const Cloud& y, bool line) {
    return line ? line_pairs(y, previous_->edge_ring, previous_->edges, d_max_)
                : plane_pairs(y, previous_->plane_ring, previous_->planes, d_max_);
  };
  return align(motion_, place, pair, share, odometry_solver_, lego_);
}

void Loam::mapping(const Cloud& corrected, const Features& features) {
  Pose3 pose = slam::core::compose(correction_, odometry_);
  if (!map_[0].empty() || !map_[1].empty()) {
    const std::array<KdTree, 2> trees{KdTree(map_[0]), KdTree(map_[1])};
    const Clouds own{slam::core::selected(corrected, features.edges),
                     slam::core::selected(corrected, features.planes)};
    const Place place = [&](const Pose3& t) {
      return Clouds{slam::core::moved(t, own[0]), slam::core::moved(t, own[1])};
    };
    const FindPairs pair = [&](const Cloud& y, bool line) {
      return slam::core::map_pairs(y, trees[line ? 0 : 1], line);
    };
    const std::array<std::vector<double>, 2> share{std::vector<double>(own[0].size(), 1.0),
                                                   std::vector<double>(own[1].size(), 1.0)};
    pose = align(pose, place, pair, share, map_solver_).pose;
    correction_ = slam::core::compose(pose, slam::core::inverse(odometry_));
  }
  const std::array<const std::vector<int>*, 2> rows{&features.edge_targets,
                                                    &features.plane_targets};
  for (int kind = 0; kind < 2; ++kind) {
    Cloud grown = std::move(map_[kind]);
    for (const Vec3& p : slam::core::moved(pose, slam::core::selected(corrected, *rows[kind]))) {
      grown.push_back(p);
    }
    map_[kind] = slam::core::selected(grown, slam::core::voxel_filter(grown, voxel_[kind]));
  }
}

slam::core::EstimateResult Loam::finalize(slam::core::TraceRecorder*) {
  slam::core::EstimateResult out;
  out.poses = poses_;
  return out;
}

}  // namespace slam::lidar_odometry
