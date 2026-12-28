#include "slam/registration/gicp.hpp"

#include <utility>

#include "slam/core/deskew.hpp"
#include "slam/core/robust_loss.hpp"
#include "slam/core/se3.hpp"

namespace slam::registration {

using slam::core::kUnit;
using slam::core::Neighbor;
using slam::core::Pose3;
using slam::core::Symmetric;
using slam::core::Vec3;

namespace {

ResidualKind kind_of(const std::string& name) {
  if (name == "point_to_point") return ResidualKind::PointToPoint;
  return name == "point_to_plane" ? ResidualKind::PointToPlane : ResidualKind::Gicp;
}

std::vector<Vec3> every(const std::vector<Vec3>& all, int stride) {
  std::vector<Vec3> out;
  for (std::size_t i = 0; i < all.size(); i += static_cast<std::size_t>(stride)) {
    out.push_back(all[i]);
  }
  return out;
}

}  // namespace

Surface::Surface(std::vector<Vec3> points, int neighbors) : tree(std::move(points)) {
  normals.reserve(tree.points().size());
  for (const Vec3& p : tree.points()) {
    normals.push_back(slam::core::shape(tree.points(), tree.nearest(p, neighbors)).axes[2]);
  }
}

Symmetric pair_information(ResidualKind kind, double sigma, const Pose3& pose, const Vec3& na,
                           const Vec3& nb) {
  const double variance = sigma * sigma;
  Symmetric out = kind == ResidualKind::PointToPoint ? kUnit : slam::core::outer(nb);
  if (kind != ResidualKind::Gicp) {
    for (double& v : out) v /= variance;
    return out;
  }
  const double flat = 1.0 - variance;
  const Symmetric turned = slam::core::outer(slam::core::rotate(pose.r, na));
  for (int k = 0; k < 6; ++k) out[k] = 2.0 * kUnit[k] - flat * (out[k] + turned[k]);
  return slam::core::symmetric_inverse(out);
}

Alignment align(const std::vector<Vec3>& source, const std::vector<Vec3>& normals,
                const Surface& target, const Pose3& start, const GicpSettings& s) {
  Alignment out{start, {}};
  for (int it = 0; it < s.max_iterations; ++it) {
    slam::core::NormalEquations equations;
    double cost = 0.0;
    double total = 0.0;
    int pairs = 0;
    for (std::size_t i = 0; i < source.size(); ++i) {
      const Vec3 y = slam::core::act(out.pose, source[i]);
      const std::vector<Neighbor> found = target.tree.nearest(y, 1, s.d_max);
      if (found.empty()) continue;
      const int j = found[0].index;
      const Vec3& q = target.tree.points()[j];
      const Vec3 e{y[0] - q[0], y[1] - q[1], y[2] - q[2]};
      const Symmetric m =
          pair_information(s.residual, s.sigma, out.pose, normals[i], target.normals[j]);
      const double square = slam::core::squared_error(e, m);
      const double weight =
          s.threshold > 0.0 ? slam::core::cauchy(square, s.threshold) : 1.0;
      equations.add(y, e, m, weight);
      cost += weight * square;
      total += weight;
      ++pairs;
    }
    if (pairs < 6) break;
    const slam::core::Matrix h = equations.h();
    const auto [x, rank] = slam::core::solve_determined(
        h, equations.b(), s.min_information * total / (s.sigma * s.sigma));
    out.history.push_back({out.pose, cost, pairs, h, rank});
    out.pose = slam::core::compose(slam::core::step_pose(x), out.pose);
    if (slam::core::largest(x) <= s.eps) break;
  }
  return out;
}

Gicp::Gicp(slam::core::ParamSet params)
    : Estimator(std::move(params)),
      settings_{kind_of(params_.get_string("residual")), params_.get_float("sigma"),
                params_.get_float("d_max"),              params_.get_float("threshold"),
                params_.get_float("min_information"),    params_.get_float("eps"),
                params_.get_int("max_iterations")},
      neighbors_(params_.get_int("neighbors")),
      stride_(params_.get_int("stride")) {}

void Gicp::update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) {
  const slam::core::Episode& episode = *episode_;
  if (!lidar_) {
    lidar_.emplace(*episode.lidar, *episode.tick);
    pose_ = episode.start->pose;
    motion_ = slam::core::first_motion(*episode.start,
                                       static_cast<double>(episode.lidar->every) * *episode.tick);
  }
  if (step.cloud) {
    std::vector<Vec3> points;
    for (const slam::core::LidarPoint& p : lidar_->decode(*step.cloud)) {
      points.push_back(slam::core::act(lidar_->mount(), p.point));
    }
    Surface scan(std::move(points), neighbors_);
    if (previous_) {
      motion_ = align(every(scan.tree.points(), stride_), every(scan.normals, stride_), *previous_,
                      motion_, settings_)
                    .pose;
    }
    // The first scan has no predecessor and keeps the motion of the start velocity.
    pose_ = slam::core::compose(pose_, motion_);
    previous_ = std::move(scan);
  }
  const slam::core::Pose pose = slam::core::planar_pose(pose_);
  poses_.push_back(pose);
  if (recorder != nullptr) {
    recorder->pose_estimated(step.t, pose);
    recorder->pose3_estimated(step.t, pose_);
  }
}

slam::core::EstimateResult Gicp::finalize(slam::core::TraceRecorder*) {
  slam::core::EstimateResult out;
  out.poses = poses_;
  return out;
}

}  // namespace slam::registration
