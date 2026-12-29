#include "slam/core/lidar_features.hpp"

#include <algorithm>
#include <numeric>

namespace slam::core {

namespace {

// A step in range between adjacent returns above this share of the nearer one is not a surface
// that the sensor sees at a usable angle.
constexpr double kGap = 0.1;
constexpr int kSectors = 4;
// Features to align and targets, per sector.
constexpr int kEdges = 2, kEdgeTargets = 10, kPlanes = 4;
// Ratio of the two largest eigenvalues from which the points form a line.
constexpr double kLineRatio = 3.0;

Vec3 minus(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

// The returns of every ring, in firing order.
std::vector<std::vector<int>> rings_of(const std::vector<int>& ring) {
  const int count = ring.empty() ? 0 : *std::max_element(ring.begin(), ring.end()) + 1;
  std::vector<std::vector<int>> out(count);
  for (std::size_t i = 0; i < ring.size(); ++i) out[ring[i]].push_back(static_cast<int>(i));
  return out;
}

// The first `count` allowed positions that are farther than `window` from every position taken
// before. Marks the surroundings of each one as taken.
std::vector<int> pick(const std::vector<int>& ordered, const std::vector<int>& own,
                      const std::vector<bool>& allowed, std::vector<bool>& taken, int window,
                      int count) {
  std::vector<int> found;
  const int n = static_cast<int>(own.size());
  for (int k : ordered) {
    if (static_cast<int>(found.size()) == count) break;
    if (!allowed[own[k]] || taken[k]) continue;
    found.push_back(own[k]);
    for (int i = std::max(0, k - window); i < std::min(n, k + window + 1); ++i) taken[i] = true;
  }
  return found;
}

}  // namespace

std::vector<double> curvature(const Cloud& points, const std::vector<int>& ring, int window) {
  std::vector<double> out(points.size(), -1.0);
  for (const std::vector<int>& own : rings_of(ring)) {
    const int n = static_cast<int>(own.size());
    for (int i = window; i < n - window; ++i) {
      const Vec3& center = points[own[i]];
      Vec3 total{};
      for (int k = -window; k <= window; ++k) {
        if (k == 0) continue;
        const Vec3 d = minus(center, points[own[i + k]]);
        for (int a = 0; a < 3; ++a) total[a] += d[a];
      }
      out[own[i]] = length(total) /
                    (2.0 * static_cast<double>(window) * length(center));
    }
  }
  return out;
}

std::vector<bool> unreliable(const Cloud& points, const std::vector<int>& ring, int window) {
  std::vector<bool> out(points.size(), false);
  for (const std::vector<int>& own : rings_of(ring)) {
    const int n = static_cast<int>(own.size());
    for (int k = 0; k + 1 < n; ++k) {
      const double here = length(points[own[k]]);
      const double next = length(points[own[k + 1]]);
      const double step = next - here;
      if (step > kGap * here) {
        for (int i = k + 1; i < std::min(n, k + 1 + window); ++i) out[own[i]] = true;
      }
      if (-step > kGap * next) {
        for (int i = std::max(0, k + 1 - window); i < k + 1; ++i) out[own[i]] = true;
      }
    }
  }
  return out;
}

Features extract(const Cloud& points, const std::vector<int>& ring, int window, double threshold,
                 double spacing, const std::vector<bool>* ground) {
  Features out;
  out.curvature = curvature(points, ring, window);
  out.ground = ground != nullptr ? *ground : std::vector<bool>(points.size(), false);
  const std::vector<double>& c = out.curvature;
  const std::vector<bool> bad = unreliable(points, ring, window);
  std::vector<bool> edge_ok(points.size()), plane_ok(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const bool usable = c[i] >= 0.0 && !bad[i];
    edge_ok[i] = usable && c[i] > threshold && !out.ground[i];
    plane_ok[i] = usable && c[i] <= threshold && (ground == nullptr || out.ground[i]);
  }
  for (const std::vector<int>& own : rings_of(ring)) {
    const int n = static_cast<int>(own.size());
    std::vector<bool> taken(own.size(), false);
    for (int sector = 0; sector < kSectors; ++sector) {
      const int a = n * sector / kSectors;
      const int b = n * (sector + 1) / kSectors;
      std::vector<int> rising(b - a);
      std::iota(rising.begin(), rising.end(), a);
      std::vector<int> falling = rising;
      std::stable_sort(rising.begin(), rising.end(),
                       [&](int i, int j) { return c[own[i]] < c[own[j]]; });
      std::stable_sort(falling.begin(), falling.end(),
                       [&](int i, int j) { return c[own[i]] > c[own[j]]; });
      const std::vector<int> sharp = pick(falling, own, edge_ok, taken, window, kEdgeTargets);
      const std::size_t few = std::min<std::size_t>(kEdges, sharp.size());
      out.edges.insert(out.edges.end(), sharp.begin(), sharp.begin() + few);
      out.edge_targets.insert(out.edge_targets.end(), sharp.begin(), sharp.end());
      const std::vector<int> flat = pick(rising, own, plane_ok, taken, window, kPlanes);
      out.planes.insert(out.planes.end(), flat.begin(), flat.end());
    }
    std::vector<int> candidates;
    for (int i : own) {
      if (plane_ok[i]) candidates.push_back(i);
    }
    for (int k : voxel_filter(selected(points, candidates), spacing)) {
      out.plane_targets.push_back(candidates[k]);
    }
  }
  for (std::vector<int>* found :
       {&out.edges, &out.planes, &out.edge_targets, &out.plane_targets}) {
    std::sort(found->begin(), found->end());
  }
  return out;
}

std::vector<Pair> map_pairs(const Cloud& y, const NearestPoints& tree, bool line,
                            const Neighborhood& near) {
  std::vector<Pair> out;
  for (std::size_t i = 0; i < y.size(); ++i) {
    const std::vector<Neighbor> found = tree.nearest(y[i], near.count, near.radius);
    if (static_cast<int>(found.size()) < near.count) continue;
    const Shape fit = shape(tree.points(), found);
    if (line && fit.values[0] > kLineRatio * fit.values[1]) {
      out.push_back({static_cast<int>(i), fit.mean, line_projector(fit.axes[0])});
    } else if (!line && fit.values[2] < near.spread) {
      out.push_back({static_cast<int>(i), fit.mean, outer(fit.axes[2])});
    }
  }
  return out;
}

// I - u u^T for a unit vector u.
Symmetric line_projector(const Vec3& u) {
  Symmetric out = outer(u);
  for (int k = 0; k < 6; ++k) out[k] = kUnit[k] - out[k];
  return out;
}

}  // namespace slam::core
