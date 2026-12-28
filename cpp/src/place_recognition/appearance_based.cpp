#include "slam/place_recognition/appearance_based.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numeric>

#include "slam/core/camera.hpp"
#include "slam/core/libm.hpp"
#include "slam/core/matching.hpp"
#include "slam/core/points.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/world.hpp"
#include "slam/visual_geometry/epipolar_geometry.hpp"

namespace slam::place_recognition {

using core::Descriptor;
using core::Feature;
using core::Point;
using core::Pose;
using core::Rng;
using core::Vec3;

namespace {

constexpr double kSpacing = 1.0;  // between neighboring objects on a wall
constexpr double kGap = 0.01;     // between a point and its wall
constexpr int kPointsPerObject = 8;
constexpr double kVariation = 0.08;  // share of bits in which a point differs from its prototype
constexpr double kLookAhead = 1.5;   // the robot faces the point of its path this far ahead
// Directions of travel, counterclockwise. The outer wall is on the right, at (dy, -dx).
constexpr double kDirections[4][2] = {{1.0, 0.0}, {0.0, 1.0}, {-1.0, 0.0}, {0.0, -1.0}};

struct Placed {
  double along = 0.0;
  double wall = 0.0;
  WallObject object;
};

}  // namespace

core::CameraConfig corridor_camera() {
  core::CameraConfig c;
  c.width = 320;
  c.height = 240;
  c.fx = c.fy = 200.0;
  c.cx = 160.0;
  c.cy = 120.0;
  c.depth_min = 0.5;
  c.depth_max = 7.0;
  c.sigma_pixel = 0.5;
  c.mount = {0.2, 0.0, 1.1, 0.0, 0.0, 0.0};
  c.p_detect = 0.8;
  c.false_rate = 8.0;
  c.ids_given = false;
  c.descriptor_flip = 0.05;
  return c;
}

WallObject draw_object(const std::vector<Descriptor>& prototypes, Rng& rng) {
  WallObject out;
  for (int k = 0; k < kPointsPerObject; ++k) {
    const double along = 0.8 * rng.uniform01() - 0.4;
    out.offsets.push_back({along, 0.2 + 2.0 * rng.uniform01()});
    const Descriptor& kind =
        prototypes[static_cast<size_t>(rng.below(static_cast<int>(prototypes.size())))];
    out.descriptors.push_back(core::flip_bits(rng, kind, kVariation));
  }
  return out;
}

Style draw_style(int n_prototypes, int n_common, Rng& rng) {
  Style out;
  for (int k = 0; k < n_prototypes; ++k) out.prototypes.push_back(core::draw_descriptor(rng));
  for (int k = 0; k < n_common; ++k) out.common.push_back(draw_object(out.prototypes, rng));
  return out;
}

Building build(const Style& style, double repeated, bool twin, Rng& rng) {
  std::vector<std::vector<Placed>> sides;
  for (int side = 0; side < 4; ++side) {
    if (twin && side == 2) {
      const std::vector<Placed> first = sides[0];
      sides.push_back(first);
      continue;
    }
    std::vector<Placed> objects;
    for (const auto& [reach, wall] :
         {std::pair{kOuter, kOuter - kGap}, std::pair{kInner, kInner + kGap}}) {
      for (int k = 0; k < static_cast<int>(2.0 * reach / kSpacing); ++k) {
        const double along = -reach + (static_cast<double>(k) + 0.5) * kSpacing;
        if (rng.uniform01() < repeated) {
          const int chosen = rng.below(static_cast<int>(style.common.size()));
          objects.push_back({along, wall, style.common[static_cast<size_t>(chosen)]});
        } else {
          objects.push_back({along, wall, draw_object(style.prototypes, rng)});
        }
      }
    }
    sides.push_back(std::move(objects));
  }
  Building out;
  for (size_t side = 0; side < 4; ++side) {
    const double dx = kDirections[side][0], dy = kDirections[side][1];
    for (const Placed& p : sides[side]) {
      for (size_t k = 0; k < p.object.offsets.size(); ++k) {
        const double s = p.along + p.object.offsets[k][0];
        out.points.push_back(
            {dx * s + dy * p.wall, dy * s - dx * p.wall, p.object.offsets[k][1]});
        out.descriptors.push_back(p.object.descriptors[k]);
      }
    }
  }
  return out;
}

Point ring_point(double s, double shift) {
  const double side = 2.0 * kCenterLine;
  const int turns = static_cast<int>(std::floor(s / side));
  const double dx = kDirections[turns % 4][0], dy = kDirections[turns % 4][1];
  const double a = s - static_cast<double>(turns) * side - kCenterLine;
  const double wall = kCenterLine + shift;
  return {dx * a + dy * wall, dy * a - dx * wall};
}

Pose ring_pose(double s, double shift) {
  const Point at = ring_point(s, shift);
  const Point ahead = ring_point(s + kLookAhead, shift);
  return {at.x, at.y, std::atan2(ahead.y - at.y, ahead.x - at.x)};
}

std::vector<Descriptor> View::descriptors() const {
  std::vector<Descriptor> out;
  for (const Feature& f : features) {
    if (f.descriptor) out.push_back(*f.descriptor);
  }
  return out;
}

std::vector<View> drive(const Building& building, const core::CameraConfig& camera, int count,
                        double step, double shift, long long seed) {
  core::WorldConfig config;
  config.boxes.push_back({{-kInner, -kInner, 0.0}, {kInner, kInner, 3.0}});
  const core::World world(config);
  core::CameraSimulator simulator(
      camera, building.points, building.descriptors,
      [&](const Vec3& eye, const Vec3& point) { return world.blocked(eye, point); }, seed);
  const double lap = 8.0 * kCenterLine;
  std::vector<View> views;
  for (int k = 0; k < count; ++k) {
    const double s = static_cast<double>(k) * step;
    const Pose pose = ring_pose(s, s >= lap ? shift : 0.0);
    core::Step seen;
    simulator.observe(core::camera_pose(core::lift(pose), camera), seen);
    views.push_back({pose, std::move(seen.features)});
  }
  return views;
}

bool same_place(const Pose& a, const Pose& b, double radius, double min_cosine) {
  const double dx = a.x - b.x, dy = a.y - b.y;
  const double turn = core::libm_cos(a.theta) * core::libm_cos(b.theta) +
                      core::libm_sin(a.theta) * core::libm_sin(b.theta);
  return dx * dx + dy * dy <= radius * radius && turn >= min_cosine;
}

int geometric_inliers(const std::vector<Feature>& a, const std::vector<Feature>& b,
                      const core::CameraConfig& camera, Rng& rng, double threshold,
                      int max_trials) {
  std::vector<Point> left, right;
  auto split = [&](const std::vector<Feature>& features, std::vector<Point>& points) {
    std::vector<Descriptor> out;
    for (const Feature& f : features) {
      if (!f.descriptor) continue;
      const Vec3 ray = core::back_project(camera, {f.u, f.v});
      points.push_back({ray[0], ray[1]});
      out.push_back(*f.descriptor);
    }
    return out;
  };
  const std::vector<Descriptor> query = split(a, left);
  const std::vector<Descriptor> train = split(b, right);
  std::vector<Point> p, q;
  for (const core::Match& m : core::match(query, train)) {
    p.push_back(left[static_cast<size_t>(m.query)]);
    q.push_back(right[static_cast<size_t>(m.train)]);
  }
  const auto found = visual_geometry::estimate_relative_pose(p, q, threshold / camera.fx, rng,
                                                             0.99, max_trials);
  return found ? static_cast<int>(found->inliers.size()) : 0;
}

std::vector<int> streaks(const std::vector<int>& images, int near) {
  std::vector<int> out;
  for (size_t t = 0; t < images.size(); ++t) {
    if (images[t] < 0) {
      out.push_back(0);
      continue;
    }
    const bool steady =
        t > 0 && images[t - 1] >= 0 && std::abs(images[t] - images[t - 1]) <= near;
    out.push_back(steady ? out.back() + 1 : 1);
  }
  return out;
}

std::vector<Candidate> candidates(const std::vector<core::BowVector>& vectors, int size,
                                  int exclude, int near) {
  core::InvertedIndex index(size);
  std::vector<Candidate> out(vectors.size());
  std::vector<int> images(vectors.size(), -1);
  for (size_t t = 0; t < vectors.size(); ++t) {
    if (t >= static_cast<size_t>(exclude)) index.add(vectors[t - static_cast<size_t>(exclude)]);
    const std::vector<double> scores = index.scores(vectors[t]);
    const auto best = std::max_element(scores.begin(), scores.end());
    if (best == scores.end() || *best <= 0.0) continue;
    Candidate& c = out[t];
    c.image = images[t] = static_cast<int>(best - scores.begin());
    c.score = *best;
    // A blurred or empty previous image would make every candidate look good.
    c.normalized = c.score / std::max(core::similarity(vectors[t], vectors[t - 1]), 0.05);
  }
  const std::vector<int> lengths = streaks(images, near);
  for (size_t t = 0; t < out.size(); ++t) out[t].streak = lengths[t];
  return out;
}

std::vector<Operating> precision_recall(const std::vector<double>& scores,
                                        const std::vector<bool>& correct, int positives) {
  std::vector<size_t> order(scores.size());
  std::iota(order.begin(), order.end(), size_t{0});
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return scores[a] > scores[b]; });
  std::vector<Operating> out;
  int right = 0;
  for (size_t k = 0; k < order.size(); ++k) {
    if (correct[order[k]]) ++right;
    if (k + 1 < order.size() && scores[order[k + 1]] == scores[order[k]]) continue;
    out.push_back({scores[order[k]], static_cast<double>(right) / static_cast<double>(k + 1),
                   positives ? static_cast<double>(right) / static_cast<double>(positives) : 0.0});
  }
  return out;
}

double recall_at_full_precision(const std::vector<Operating>& curve) {
  double out = 0.0;
  for (const Operating& p : curve) {
    if (p.precision == 1.0) out = std::max(out, p.recall);
  }
  return out;
}

}  // namespace slam::place_recognition
