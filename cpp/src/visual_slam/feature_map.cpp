#include "slam/visual_slam/feature_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "slam/core/alignment.hpp"
#include "slam/core/camera.hpp"
#include "slam/core/factors.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/matching.hpp"
#include "slam/core/reprojection.hpp"
#include "slam/core/se3.hpp"
#include "slam/visual_geometry/bundle_adjustment.hpp"
#include "slam/visual_geometry/epipolar_geometry.hpp"
#include "slam/visual_geometry/perspective_n_point.hpp"
#include "slam/visual_geometry/triangulation.hpp"

namespace slam::visual_slam {

using namespace core;
namespace vg = visual_geometry;

namespace {

// A point in front of the camera by less than this cannot be projected reliably (m).
constexpr double kNear = 0.05;
// Rounds of refinement and new choice of the inliers. The set is usually stable after two.
constexpr int kMaxRounds = 4;

size_t ix(int i) { return static_cast<size_t>(i); }

std::vector<Descriptor> descriptors(const std::vector<Feature>& features,
                                    const std::vector<int>& of) {
  std::vector<Descriptor> out;
  for (const int f : of) out.push_back(described(features[ix(f)]));
  return out;
}

std::vector<Descriptor> descriptors(const std::vector<Feature>& features) {
  std::vector<Descriptor> out;
  for (const Feature& f : features) out.push_back(described(f));
  return out;
}

double distance(const Vec3& a, const Vec3& b) {
  return core::length({a[0] - b[0], a[1] - b[1], a[2] - b[2]});
}

// `after`, scaled about the center of camera `fixed` so that camera `reference` is as far from
// it as in `before`. The reprojection errors do not change.
vg::Bundle with_length_of(const vg::Bundle& before, vg::Bundle after, size_t fixed,
                          size_t reference) {
  const Vec3 c = after.poses[fixed].t;
  const double scale =
      distance(before.poses[reference].t, c) / distance(after.poses[reference].t, c);
  const auto rescale = [&](Vec3& v) {
    for (size_t i = 0; i < 3; ++i) v[i] = c[i] + scale * (v[i] - c[i]);
  };
  for (Pose3& pose : after.poses) rescale(pose.t);
  for (Vec3& point : after.points) rescale(point);
  return after;
}

}  // namespace

const Descriptor& described(const Feature& feature) {
  if (!feature.descriptor) {
    throw std::invalid_argument("a visual estimator needs features with descriptors");
  }
  return *feature.descriptor;
}

Settings Settings::of(const ParamSet& params) {
  Settings out;
  out.camera.width = params.get_int("width");
  out.camera.height = params.get_int("height");
  out.camera.fx = params.get_float("fx");
  out.camera.fy = params.get_float("fy");
  out.camera.cx = params.get_float("cx");
  out.camera.cy = params.get_float("cy");
  out.camera.depth_min = 0.0;
  out.camera.depth_max = std::numeric_limits<double>::infinity();
  out.camera.sigma_pixel = params.get_float("sigma_pixel");
  out.camera.baseline = params.get_float("baseline");
  out.stereo = params.get_string("camera_mode") == "stereo";
  out.max_hamming = params.get_int("max_hamming");
  out.match_ratio = params.get_float("match_ratio");
  out.threshold = params.get_float("reprojection_threshold");
  out.confidence = params.get_float("confidence");
  out.max_trials = params.get_int("max_trials");
  out.min_inliers = params.get_int("min_inliers");
  out.min_parallax = params.get_float("min_parallax_deg") * (kPi / 180.0);
  out.start_parallax = params.get_float("start_parallax_deg") * (kPi / 180.0);
  out.min_disparity = params.get_float("min_disparity");
  out.huber = params.get_float("huber");
  out.max_iterations = params.get_int("max_iterations");
  return out;
}

// --- measurements ---

std::vector<double> FeatureMap::pixel(const Feature& feature) const {
  if (settings_.stereo && feature.u_right) return {feature.u, feature.v, *feature.u_right};
  return {feature.u, feature.v};
}

double FeatureMap::error(const Pose3& pose, const Vec3& position, const Feature& feature) const {
  const Vec3 p = act_inverse(pose, position);
  if (!(p[2] > kNear)) return std::numeric_limits<double>::infinity();
  const std::vector<double> measured = pixel(feature);
  const Vector predicted = predict_pixel(settings_.camera, p, measured.size() == 3);
  double total = 0.0;
  for (size_t i = 0; i < measured.size(); ++i) {
    total += (measured[i] - predicted[i]) * (measured[i] - predicted[i]);
  }
  return std::sqrt(total);
}

Point FeatureMap::ray(const Feature& feature) const {
  const Vec3 r = back_project(settings_.camera, {feature.u, feature.v});
  return {r[0], r[1]};
}

// --- a new frame against the map ---

std::vector<int> FeatureMap::points_of(const std::vector<int>& of) const {
  std::set<int> out;
  for (const int k : of) {
    for (const int p : at(k).points) {
      if (p >= 0) out.insert(p);
    }
  }
  return {out.begin(), out.end()};
}

Matches FeatureMap::match_points(const std::vector<Feature>& features,
                                 const std::vector<int>& ids) const {
  std::vector<Descriptor> known;
  for (const int i : ids) known.push_back(points.at(i).descriptor);
  Matches out;
  for (const Match& m :
       match(descriptors(features), known, settings_.max_hamming, settings_.match_ratio)) {
    out.emplace_back(m.query, ids[ix(m.train)]);
  }
  return out;
}

Matches FeatureMap::confirmed(const Pose3& pose, const std::vector<Feature>& features,
                              const Matches& matches) const {
  Matches out;
  for (const auto& [f, p] : matches) {
    if (error(pose, points.at(p).position, features[ix(f)]) <= settings_.threshold) {
      out.emplace_back(f, p);
    }
  }
  return out;
}

std::optional<Located> FeatureMap::locate(const std::vector<Feature>& features,
                                          const std::vector<int>& ids, Rng& rng) const {
  return locate_from(features, match_points(features, ids), rng);
}

std::optional<Located> FeatureMap::locate_from(const std::vector<Feature>& features,
                                               const Matches& matches, Rng& rng) const {
  std::vector<Vec3> known;
  std::vector<Pixel> pixels;
  for (const auto& [f, p] : matches) {
    known.push_back(points.at(p).position);
    pixels.push_back({features[ix(f)].u, features[ix(f)].v});
  }
  const auto found = vg::estimate_pose(settings_.camera, known, pixels, settings_.threshold, rng,
                                       settings_.confidence, settings_.max_trials);
  if (!found) return std::nullopt;
  return refine(found->refined, features, matches);
}

std::optional<Located> FeatureMap::refine(const Pose3& start, const std::vector<Feature>& features,
                                          const Matches& matches) const {
  Pose3 pose = start;
  Matches kept = confirmed(start, features, matches);
  for (int round = 0; round < kMaxRounds; ++round) {
    if (static_cast<int>(kept.size()) < settings_.min_inliers) return std::nullopt;
    std::vector<Variable> variables{pose3_variable(pose)};
    std::vector<Residual> residuals;
    for (size_t n = 0; n < kept.size(); ++n) {
      variables.push_back(point3_variable(points.at(kept[n].second).position, true));
      residuals.push_back(reprojection_residual(0, static_cast<int>(n) + 1, settings_.camera,
                                                pixel(features[ix(kept[n].first)])));
    }
    Options options;
    options.max_iterations = settings_.max_iterations;
    options.step_tolerance = 1e-6;
    pose = to_pose3(
        optimize(variables, residuals, options, vg::huber_weights(settings_.huber)).state[0]);
    Matches again = confirmed(pose, features, matches);
    if (again == kept) break;
    kept = std::move(again);
  }
  if (static_cast<int>(kept.size()) < settings_.min_inliers) return std::nullopt;
  return Located{pose, kept};
}

// --- growth ---

int FeatureMap::add_keyframe(int step, const Pose3& pose, const std::vector<Feature>& features,
                             const Matches& matches) {
  const int k = static_cast<int>(keyframes.size());
  keyframes.push_back({step, pose, features, std::vector<int>(features.size(), -1)});
  for (const auto& [f, p] : matches) observe(k, f, p);
  return k;
}

void FeatureMap::observe(int k, int f, int p) {
  at(k).points[ix(f)] = p;
  points.at(p).seen[k] = f;
}

int FeatureMap::create(const Vec3& position, const Descriptor& descriptor) {
  const int p = next_++;
  points[p] = {position, descriptor, {}};
  return p;
}

void FeatureMap::associate(int k, const std::vector<int>& ids) {
  const Keyframe& frame = at(k);
  std::vector<int> open;
  for (size_t f = 0; f < frame.points.size(); ++f) {
    if (frame.points[f] < 0) open.push_back(static_cast<int>(f));
  }
  std::vector<Descriptor> known;
  for (const int i : ids) known.push_back(points.at(i).descriptor);
  for (const Match& m : nearest(descriptors(frame.features, open), known)) {
    const int f = open[ix(m.query)], p = ids[ix(m.train)];
    const auto it = points.find(p);
    if (m.distance > settings_.max_hamming || it == points.end()) continue;
    if (it->second.seen.count(k) > 0) {
      rejected_.insert({k, f});
    } else if (error(frame.pose, it->second.position, frame.features[ix(f)]) <=
               settings_.threshold) {
      observe(k, f, p);
    } else if (it->second.seen.size() == 1) {
      remove(p);
    } else {
      rejected_.insert({k, f});
    }
  }
}

std::vector<int> FeatureMap::free_features(int k) const {
  std::vector<int> out;
  const std::vector<int>& of = at(k).points;
  for (size_t f = 0; f < of.size(); ++f) {
    const int i = static_cast<int>(f);
    if (of[f] < 0 && rejected_.count({k, i}) == 0) out.push_back(i);
  }
  return out;
}

int FeatureMap::add_stereo_points(int k) {
  const CameraConfig& camera = settings_.camera;
  int created = 0;
  for (const int f : free_features(k)) {
    const Feature& feature = at(k).features[ix(f)];
    if (!feature.u_right) continue;
    const double d = feature.u - *feature.u_right;
    if (d < settings_.min_disparity) continue;
    const double z = camera.fx * *camera.baseline / d;
    const Point r = ray(feature);
    observe(k, f, create(act(at(k).pose, {r.x * z, r.y * z, z}), described(feature)));
    ++created;
  }
  return created;
}

int FeatureMap::triangulate_pair(int a, int b) {
  const Keyframe &first = at(a), &second = at(b);
  const std::vector<int> free_a = free_features(a), free_b = free_features(b);
  int created = 0;
  for (const Match& m : match(descriptors(second.features, free_b),
                              descriptors(first.features, free_a), settings_.max_hamming,
                              settings_.match_ratio)) {
    const int fa = free_a[ix(m.train)], fb = free_b[ix(m.query)];
    const Feature &in_a = first.features[ix(fa)], &in_b = second.features[ix(fb)];
    const auto position = vg::triangulate({first.pose, second.pose}, {ray(in_a), ray(in_b)});
    if (!position ||
        vg::parallax(first.pose, second.pose, *position) < settings_.min_parallax ||
        error(first.pose, *position, in_a) > settings_.threshold ||
        error(second.pose, *position, in_b) > settings_.threshold) {
      continue;
    }
    const int p = create(*position, described(in_b));
    observe(a, fa, p);
    observe(b, fb, p);
    ++created;
  }
  return created;
}

bool FeatureMap::start_from(const std::vector<Frame>& frames, const Pose3& origin, double length,
                            Rng& rng) {
  const Frame &first = frames.front(), &last = frames.back();
  std::vector<Point> p, q;
  for (const Match& m : match(descriptors(last.features), descriptors(first.features),
                              settings_.max_hamming, settings_.match_ratio)) {
    p.push_back(ray(first.features[ix(m.train)]));
    q.push_back(ray(last.features[ix(m.query)]));
  }
  const auto relative =
      vg::estimate_relative_pose(p, q, settings_.threshold / settings_.camera.fx, rng,
                                 settings_.confidence, settings_.max_trials);
  if (!relative || static_cast<int>(relative->inliers.size()) < settings_.min_inliers) return false;
  const Pose3 moved = inverse(relative->refined);
  const Pose3 end = compose(
      origin, {moved.r, {length * moved.t[0], length * moved.t[1], length * moved.t[2]}});
  const int newest = static_cast<int>(frames.size()) - 1;
  reference_ = newest;
  for (int n = 0; n <= newest; ++n) {
    const Pose3 between =
        interpolate(origin, end, static_cast<double>(n) / static_cast<double>(newest));
    add_keyframe(frames[ix(n)].step, between, frames[ix(n)].features, {});
  }
  triangulate_pair(0, newest);
  std::vector<double> angles;
  std::vector<int> ids, all;
  for (const auto& [id, point] : points) {
    angles.push_back(vg::parallax(origin, end, point.position));
    ids.push_back(id);
  }
  std::sort(angles.begin(), angles.end());
  if (static_cast<int>(angles.size()) < settings_.min_inliers ||
      angles[angles.size() / 2] < settings_.start_parallax) {
    keyframes.clear();
    points.clear();
    reference_ = -1;
    return false;
  }
  for (int k = 1; k < newest; ++k) {
    const auto seen = locate(at(k).features, ids, rng);
    if (!seen) continue;
    at(k).pose = seen->pose;
    for (const auto& [f, id] : seen->matches) observe(k, f, id);
  }
  for (int k = 0; k <= newest; ++k) all.push_back(k);
  adjust(all);
  for (int b = 1; b <= newest; ++b) {
    for (int a = 0; a < b; ++a) triangulate_pair(a, b);
  }
  adjust(all);
  return true;
}

// --- bundle adjustment ---

void FeatureMap::adjust(const std::vector<int>& free) {
  const std::vector<int> ids = points_of(free);
  std::set<int> moving, cameras;
  for (const int k : free) {
    if (k > 0) moving.insert(k);
  }
  cameras = moving;
  for (const int p : ids) {
    for (const auto& [k, f] : points.at(p).seen) cameras.insert(k);
  }
  std::map<int, int> row;
  vg::Bundle start;
  vg::BundleOptions options;
  options.fixed_poses.clear();
  for (const int k : cameras) {
    const int i = static_cast<int>(row.size());
    row[k] = i;
    start.poses.push_back(at(k).pose);
    if (moving.count(k) == 0) options.fixed_poses.insert(i);
  }
  std::vector<vg::Observation> observations;
  for (size_t j = 0; j < ids.size(); ++j) {
    const MapPoint& point = points.at(ids[j]);
    start.points.push_back(point.position);
    for (const auto& [k, f] : point.seen) {
      observations.push_back({row[k], static_cast<int>(j), pixel(at(k).features[ix(f)])});
    }
  }
  options.huber = settings_.huber;
  options.max_iterations = settings_.max_iterations;
  options.step_tolerance = 1e-4;
  vg::Bundle found = vg::bundle_adjust(settings_.camera, start, observations, options).bundle;
  if (options.fixed_poses.size() == 1 && moving.count(reference_) > 0) {
    found = with_length_of(start, std::move(found), ix(*options.fixed_poses.begin()),
                           ix(row[reference_]));
  }
  for (const int k : cameras) at(k).pose = found.poses[ix(row[k])];
  for (size_t j = 0; j < ids.size(); ++j) points.at(ids[j]).position = found.points[j];
  remove_outliers(ids);
}

void FeatureMap::remove_outliers(const std::vector<int>& ids) {
  for (const int p : ids) {
    MapPoint& point = points.at(p);
    for (auto it = point.seen.begin(); it != point.seen.end();) {
      Keyframe& frame = at(it->first);
      const size_t f = ix(it->second);
      if (error(frame.pose, point.position, frame.features[f]) > settings_.threshold) {
        frame.points[f] = -1;
        it = point.seen.erase(it);
      } else {
        ++it;
      }
    }
    if (!supported(point)) remove(p);
  }
}

bool FeatureMap::supported(const MapPoint& point) const {
  if (point.seen.size() >= 2) return true;
  return std::any_of(point.seen.begin(), point.seen.end(), [&](const std::pair<int, int>& s) {
    return pixel(at(s.first).features[ix(s.second)]).size() == 3;
  });
}

void FeatureMap::merge(int p, int q) {
  const auto from = points.find(p);
  if (p == q || from == points.end()) return;
  for (const auto& [k, f] : from->second.seen) {
    if (points.at(q).seen.count(k) > 0) {
      at(k).points[ix(f)] = -1;
    } else {
      observe(k, f, q);
    }
  }
  points.erase(from);
}

void FeatureMap::merge_similar(int k, const std::vector<int>& ids) {
  Matches mine;
  std::vector<Feature> features;
  for (size_t f = 0; f < at(k).points.size(); ++f) {
    if (at(k).points[f] < 0) continue;
    mine.emplace_back(static_cast<int>(f), at(k).points[f]);
    features.push_back(at(k).features[f]);
  }
  for (const auto& [i, q] : match_points(features, ids)) {
    if (error(at(k).pose, points.at(q).position, features[ix(i)]) <= settings_.threshold) {
      merge(mine[ix(i)].second, q);
    }
  }
}

void FeatureMap::remove(int p) {
  for (const auto& [k, f] : points.at(p).seen) at(k).points[ix(f)] = -1;
  points.erase(p);
}

}  // namespace slam::visual_slam
