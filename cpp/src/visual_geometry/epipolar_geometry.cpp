#include "slam/visual_geometry/epipolar_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "slam/core/factors.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"
#include "slam/visual_geometry/triangulation.hpp"

namespace slam::visual_geometry {

using core::Evaluation;
using core::Matrix;
using core::Point;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

constexpr int kMaxReestimations = 5;
constexpr std::array<Vec3, 3> kAxes{{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};

// Two unit vectors that span the plane orthogonal to the unit vector t.
std::pair<Vec3, Vec3> tangent_basis(const Vec3& t) {
  const std::array<double, 3> size{std::abs(t[0]), std::abs(t[1]), std::abs(t[2])};
  const auto k = static_cast<size_t>(std::min_element(size.begin(), size.end()) - size.begin());
  const Vec3 v = core::rotate(core::skew(kAxes[k]), t);
  const double n = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  const Vec3 b{v[0] / n, v[1] / n, v[2] / n};
  return {b, core::rotate(core::skew(t), b)};
}

Vector to_vector(const Rotation& r, const Vec3& t) {
  Vector out(r.begin(), r.end());
  out.insert(out.end(), t.begin(), t.end());
  return out;
}

// R Exp(phi), and t moved along the unit sphere: five degrees of freedom.
Vector retract(const Vector& value, const Vector& delta) {
  const Pose3 pose = core::to_pose3(value);
  const Rotation r = core::multiply(pose.r, core::so3_exp({delta[0], delta[1], delta[2]}));
  const auto [b1, b2] = tangent_basis(pose.t);
  Vec3 t;
  for (size_t k = 0; k < 3; ++k) t[k] = pose.t[k] + delta[3] * b1[k] + delta[4] * b2[k];
  const double n = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
  return to_vector(r, {t[0] / n, t[1] / n, t[2] / n});
}

core::Residual sampson_residual(const Point& p, const Point& q) {
  auto evaluate = [p, q](const std::vector<Vector>& values) -> Evaluation {
    const Pose3 pose = core::to_pose3(values[0]);
    const Mat3 e = essential_from_pose(pose);
    const Vec3 a = epipolar_line(e, p), b = epipolar_line(core::transpose(e), q);
    const double n = q.x * a[0] + q.y * a[1] + a[2];
    const double s2 = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1];
    if (s2 == 0.0) return {{0.0}, {{Vector(5, 0.0)}}};
    const double s = std::sqrt(s2);
    std::vector<Mat3> changes;
    for (const Vec3& axis : kAxes) changes.push_back(core::multiply(e, core::skew(axis)));
    const auto [b1, b2] = tangent_basis(pose.t);
    changes.push_back(core::multiply(core::skew(b1), pose.r));
    changes.push_back(core::multiply(core::skew(b2), pose.r));
    Vector row;
    for (const Mat3& de : changes) {
      const Vec3 da = epipolar_line(de, p), db = epipolar_line(core::transpose(de), q);
      const double dn = q.x * da[0] + q.y * da[1] + da[2];
      const double ds = (a[0] * da[0] + a[1] * da[1] + b[0] * db[0] + b[1] * db[1]) / s;
      row.push_back((dn - n * ds / s) / s);
    }
    return {{n / s}, {{row}}};
  };
  return {{0}, {{1.0}}, evaluate};
}

std::vector<Point> pick(const std::vector<Point>& points, const std::vector<int>& which) {
  std::vector<Point> out;
  out.reserve(which.size());
  for (int i : which) out.push_back(points[static_cast<size_t>(i)]);
  return out;
}

}  // namespace

Mat3 essential_from_pose(const Pose3& second_from_first) {
  return core::multiply(core::skew(second_from_first.t), second_from_first.r);
}

Vec3 epipolar_line(const Mat3& e, const Point& p) { return core::rotate(e, {p.x, p.y, 1.0}); }

double sampson_distance(const Mat3& e, const Point& p, const Point& q) {
  const Vec3 a = epipolar_line(e, p), b = epipolar_line(core::transpose(e), q);
  const double n = q.x * a[0] + q.y * a[1] + a[2];
  const double s = a[0] * a[0] + a[1] * a[1] + b[0] * b[0] + b[1] * b[1];
  return s == 0.0 ? 0.0 : n / std::sqrt(s);
}

Matrix constraint_rows(const std::vector<Point>& p, const std::vector<Point>& q) {
  Matrix rows;
  rows.reserve(p.size());
  for (size_t i = 0; i < p.size(); ++i) {
    const auto [x, y] = p[i];
    const auto [u, v] = q[i];
    rows.push_back({u * x, u * y, u, v * x, v * y, v, x, y, 1.0});
  }
  return rows;
}

Vector constraint_singular_values(const std::vector<Point>& p, const std::vector<Point>& q) {
  return core::singular_values(constraint_rows(normalized(p, normalizing_transform(p)),
                                               normalized(q, normalizing_transform(q))));
}

Mat3 with_singular_values(const Mat3& m, const Vec3& s) {
  core::Svd f = core::svd(core::rows3(m));
  for (Vector& row : f.u) {
    for (size_t c = 0; c < 3; ++c) row[c] *= s[c];
  }
  return core::flat3(core::matmul(f.u, core::transposed(f.v)));
}

Mat3 fundamental_matrix(const std::vector<Point>& p, const std::vector<Point>& q) {
  const Similarity tp = normalizing_transform(p), tq = normalizing_transform(q);
  const Vector f = core::null_vector(constraint_rows(normalized(p, tp), normalized(q, tq)));
  Mat3 full;
  std::copy(f.begin(), f.end(), full.begin());
  const Vector s = core::svd(core::rows3(full)).s;
  const Mat3 rank2 = with_singular_values(full, {s[0], s[1], 0.0});
  return unit_norm(core::multiply(core::multiply(core::transpose(similarity_matrix(tq)), rank2),
                                  similarity_matrix(tp)));
}

Mat3 essential_matrix(const std::vector<Point>& p, const std::vector<Point>& q) {
  return with_singular_values(fundamental_matrix(p, q), {1.0, 1.0, 0.0});
}

std::vector<Pose3> decompose(const Mat3& e) {
  const core::Svd f = core::svd(core::rows3(e));
  const Mat3 u = core::flat3(f.u), vt = core::flat3(core::transposed(f.v));
  Mat3 w{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  if (core::determinant(u) * core::determinant(vt) < 0.0) {
    // E and -E are the same constraint, and negating W makes the product a rotation.
    w = {0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0};
  }
  std::vector<Pose3> poses;
  for (const Mat3& turn : {w, core::transpose(w)}) {
    const Rotation r = core::multiply(core::multiply(u, turn), vt);
    poses.push_back({r, {u[2], u[5], u[8]}});
    poses.push_back({r, {-u[2], -u[5], -u[8]}});
  }
  return poses;
}

std::vector<int> points_in_front(const std::vector<Pose3>& poses, const std::vector<Point>& p,
                                 const std::vector<Point>& q) {
  std::vector<int> counts;
  for (const Pose3& pose : poses) {
    int count = 0;
    for (size_t i = 0; i < p.size(); ++i) count += in_front_of_both(pose, p[i], q[i]) ? 1 : 0;
    counts.push_back(count);
  }
  return counts;
}

Pose3 refine_pose(const Pose3& start, const std::vector<Point>& p, const std::vector<Point>& q) {
  std::vector<core::Residual> residuals;
  for (size_t i = 0; i < p.size(); ++i) residuals.push_back(sampson_residual(p[i], q[i]));
  core::Options options;
  options.step_tolerance = 1e-9;
  const core::Variable pose{to_vector(start.r, start.t), 5, retract, false};
  return core::to_pose3(core::optimize({pose}, residuals, options).state[0]);
}

std::optional<RelativePose> estimate_relative_pose(const std::vector<Point>& p,
                                                   const std::vector<Point>& q, double threshold,
                                                   core::Rng& rng, double confidence,
                                                   int max_trials) {
  const int count = static_cast<int>(p.size());
  auto fit = [&](const std::vector<int>& sample) {
    return std::vector<Mat3>{essential_matrix(pick(p, sample), pick(q, sample))};
  };
  auto error = [&](const Mat3& e, int i) {
    return std::abs(sampson_distance(e, p[static_cast<size_t>(i)], q[static_cast<size_t>(i)]));
  };
  auto found =
      core::ransac<Mat3>(count, kEightPoints, fit, error, threshold, rng, confidence, max_trials);
  if (!found) return std::nullopt;
  const std::vector<Point> a = pick(p, found->inliers), b = pick(q, found->inliers);
  const std::vector<Pose3> poses = decompose(essential_matrix(a, b));
  const std::vector<int> counts = points_in_front(poses, a, b);
  const Pose3 linear =
      poses[static_cast<size_t>(std::max_element(counts.begin(), counts.end()) - counts.begin())];
  Pose3 refined = linear;
  std::vector<int> inliers = found->inliers;
  for (int round = 0; round < kMaxReestimations; ++round) {
    refined = refine_pose(refined, pick(p, inliers), pick(q, inliers));
    const Mat3 e = essential_from_pose(refined);
    std::vector<int> again;
    for (int i = 0; i < count; ++i) {
      if (error(e, i) <= threshold) again.push_back(i);
    }
    if (again == inliers || static_cast<int>(again.size()) < kEightPoints) break;
    inliers = std::move(again);
  }
  return RelativePose{linear, refined, inliers, counts, found->trials};
}

}  // namespace slam::visual_geometry
