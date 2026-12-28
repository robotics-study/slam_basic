#include "slam/core/kdtree.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <unordered_set>
#include <utility>

namespace slam::core {

namespace {

constexpr int kLeaf = 16;
// Voxel coordinates are packed into one integer, 17 bits for each axis.
constexpr std::int64_t kVoxelOffset = std::int64_t{1} << 16;
constexpr std::int64_t kVoxelSpan = std::int64_t{1} << 17;

bool closer(const Neighbor& a, const Neighbor& b) {
  return a.square < b.square || (a.square == b.square && a.index < b.index);
}

}  // namespace

KdTree::KdTree(std::vector<Vec3> points) : points_(std::move(points)), order_(points_.size()) {
  std::iota(order_.begin(), order_.end(), 0);
  if (!points_.empty()) build(0, static_cast<int>(points_.size()));
}

int KdTree::build(int begin, int end) {
  const int id = static_cast<int>(nodes_.size());
  nodes_.push_back({-1, 0.0, begin, end, -1, -1});
  if (end - begin <= kLeaf) return id;
  Vec3 low = points_[order_[begin]];
  Vec3 high = low;
  for (int i = begin; i < end; ++i) {
    for (int k = 0; k < 3; ++k) {
      low[k] = std::min(low[k], points_[order_[i]][k]);
      high[k] = std::max(high[k], points_[order_[i]][k]);
    }
  }
  int axis = 0;
  for (int k = 1; k < 3; ++k) {
    if (high[k] - low[k] > high[axis] - low[axis]) axis = k;
  }
  const int middle = begin + (end - begin) / 2;
  std::nth_element(order_.begin() + begin, order_.begin() + middle, order_.begin() + end,
                   [&](int a, int b) { return points_[a][axis] < points_[b][axis]; });
  const double split = points_[order_[middle]][axis];
  const int left = build(begin, middle);
  const int right = build(middle, end);
  nodes_[id].axis = axis;
  nodes_[id].split = split;
  nodes_[id].left = left;
  nodes_[id].right = right;
  return id;
}

std::vector<Neighbor> KdTree::nearest(const Vec3& query, int k, double radius) const {
  std::vector<Neighbor> best;
  best.reserve(k + 1);
  if (!nodes_.empty()) search(0, query, k, radius * radius, best);
  return best;
}

void KdTree::search(int id, const Vec3& q, int k, double limit, std::vector<Neighbor>& best) const {
  const Node& node = nodes_[id];
  if (node.axis < 0) {
    for (int i = node.begin; i < node.end; ++i) {
      const int index = order_[i];
      const double x = points_[index][0] - q[0];
      const double y = points_[index][1] - q[1];
      const double z = points_[index][2] - q[2];
      const Neighbor found{index, x * x + y * y + z * z};
      if (found.square > limit) continue;
      if (static_cast<int>(best.size()) == k && !closer(found, best.back())) continue;
      best.insert(std::upper_bound(best.begin(), best.end(), found, closer), found);
      if (static_cast<int>(best.size()) > k) best.pop_back();
    }
    return;
  }
  const double gap = q[node.axis] - node.split;
  search(gap < 0.0 ? node.left : node.right, q, k, limit, best);
  const double worst = static_cast<int>(best.size()) == k ? best.back().square : limit;
  if (gap * gap <= worst) search(gap < 0.0 ? node.right : node.left, q, k, limit, best);
}

std::vector<int> voxel_filter(const std::vector<Vec3>& points, double size) {
  std::unordered_set<std::int64_t> occupied;
  std::vector<int> kept;
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::int64_t key = 0;
    for (int k = 0; k < 3; ++k) {
      key = key * kVoxelSpan + static_cast<std::int64_t>(std::floor(points[i][k] / size)) +
            kVoxelOffset;
    }
    if (occupied.insert(key).second) kept.push_back(static_cast<int>(i));
  }
  return kept;
}

}  // namespace slam::core
