#include "slam/core/ikdtree.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace slam::core {

namespace {

constexpr int kNone = -1;
// A subtree of up to this many nodes is never rebuilt. Two nodes alone can not satisfy the balance
// criterion, and searching a few nodes too many costs less than building them again.
constexpr int kSmall = 10;

double square(const Vec3& a, const Vec3& b) {
  const double x = a[0] - b[0];
  const double y = a[1] - b[1];
  const double z = a[2] - b[2];
  return x * x + y * y + z * z;
}

bool inside(const Vec3& p, const Vec3& low, const Vec3& high) {
  for (int k = 0; k < 3; ++k) {
    if (!(low[k] <= p[k] && p[k] < high[k])) return false;
  }
  return true;
}

}  // namespace

IkdTree::IkdTree(const std::vector<Vec3>& points, double balance, double deletion)
    : balance_(balance), deletion_(deletion) {
  std::vector<int> all;
  for (const Vec3& p : points) all.push_back(slot(p));
  root_ = build(std::move(all));
}

int IkdTree::size() const {
  return root_ == kNone ? 0 : nodes_[root_].size - nodes_[root_].invalid;
}

std::vector<int> IkdTree::slots() const {
  std::vector<int> found;
  collect(root_, found);
  std::sort(found.begin(), found.end());
  return found;
}

int IkdTree::height(int node) const {
  if (node == kNone) return 0;
  return 1 + std::max(height(nodes_[node].left), height(nodes_[node].right));
}

void IkdTree::insert(const Vec3& point) { root_ = insert(root_, slot(point), 0); }

bool IkdTree::insert_downsampled(const Vec3& point, double edge) {
  Vec3 low, high, center;
  for (int k = 0; k < 3; ++k) {
    const double cell = std::floor(point[k] / edge);
    low[k] = cell * edge;
    high[k] = (cell + 1.0) * edge;
    center[k] = 0.5 * (low[k] + high[k]);
  }
  const double own = square(point, center);
  const std::vector<int> present = within(low, high);
  for (int s : present) {
    if (square(points_[s], center) <= own) return false;
  }
  if (!present.empty()) delete_box(low, high);
  insert(point);
  return true;
}

void IkdTree::delete_box(const Vec3& low, const Vec3& high) { root_ = remove(root_, low, high); }

int IkdTree::slot(const Vec3& point) {
  int node = 0;
  if (free_.empty()) {
    node = static_cast<int>(points_.size());
    points_.push_back(point);
    nodes_.emplace_back();
  } else {
    node = free_.back();
    free_.pop_back();
    points_[node] = point;
    nodes_[node] = Node{};
  }
  update(node);
  return node;
}

void IkdTree::update(int id) {
  Node& node = nodes_[id];
  node.size = 1;
  node.invalid = node.deleted ? 1 : 0;
  node.gone = node.deleted;
  node.low = node.high = points_[id];
  for (int c : {node.left, node.right}) {
    if (c == kNone) continue;
    const Node& child = nodes_[c];
    node.size += child.size;
    node.invalid += child.invalid;
    if (child.gone) continue;
    for (int k = 0; k < 3; ++k) {
      node.low[k] = node.gone ? child.low[k] : std::min(node.low[k], child.low[k]);
      node.high[k] = node.gone ? child.high[k] : std::max(node.high[k], child.high[k]);
    }
    node.gone = false;
  }
}

void IkdTree::hand_down(int id) {
  if (!nodes_[id].push) return;
  for (int c : {nodes_[id].left, nodes_[id].right}) {
    if (c != kNone) mark_gone(c);
  }
  nodes_[id].push = false;
}

void IkdTree::mark_gone(int id) {
  Node& node = nodes_[id];
  node.deleted = node.gone = node.push = true;
  node.invalid = node.size;
}

int IkdTree::insert(int id, int slot, int axis) {
  if (id == kNone) {
    nodes_[slot].axis = axis;
    return slot;
  }
  hand_down(id);
  const int own = nodes_[id].axis;
  int& child = points_[slot][own] < points_[id][own] ? nodes_[id].left : nodes_[id].right;
  child = insert(child, slot, (own + 1) % 3);
  update(id);
  return rebalanced(id);
}

int IkdTree::remove(int id, const Vec3& low, const Vec3& high) {
  if (id == kNone || nodes_[id].gone || !meets(id, low, high)) return id;
  if (inside(nodes_[id].low, low, high) && inside(nodes_[id].high, low, high)) {
    mark_gone(id);
    return id;
  }
  hand_down(id);
  if (inside(points_[id], low, high)) nodes_[id].deleted = true;
  nodes_[id].left = remove(nodes_[id].left, low, high);
  nodes_[id].right = remove(nodes_[id].right, low, high);
  update(id);
  return rebalanced(id);
}

bool IkdTree::meets(int id, const Vec3& low, const Vec3& high) const {
  const Node& node = nodes_[id];
  for (int k = 0; k < 3; ++k) {
    if (!(node.low[k] < high[k] && node.high[k] >= low[k])) return false;
  }
  return true;
}

int IkdTree::rebalanced(int id) {
  const Node& node = nodes_[id];
  if (node.size <= kSmall) return id;
  int larger = 0;
  for (int c : {node.left, node.right}) {
    if (c != kNone) larger = std::max(larger, nodes_[c].size);
  }
  if (larger < balance_ * static_cast<double>(node.size - 1) &&
      node.invalid < deletion_ * static_cast<double>(node.size)) {
    return id;
  }
  std::vector<int> valid;
  flatten(id, valid);
  rebuilt_ += static_cast<int>(valid.size());
  return build(std::move(valid));
}

// The slots of the subtree from left to right; those of deleted points become free.
void IkdTree::flatten(int id, std::vector<int>& valid) {
  if (id == kNone) return;
  hand_down(id);
  flatten(nodes_[id].left, valid);
  (nodes_[id].deleted ? free_ : valid).push_back(id);
  flatten(nodes_[id].right, valid);
}

// A balanced subtree. The median along the axis on which the points spread most becomes the root.
int IkdTree::build(std::vector<int> slots) {
  if (slots.empty()) return kNone;
  std::array<double, 3> spread{};
  for (int k = 0; k < 3; ++k) {
    const auto [least, most] = std::minmax_element(
        slots.begin(), slots.end(), [&](int a, int b) { return points_[a][k] < points_[b][k]; });
    spread[k] = points_[*most][k] - points_[*least][k];
  }
  const int axis =
      static_cast<int>(std::max_element(spread.begin(), spread.end()) - spread.begin());
  std::sort(slots.begin(), slots.end(), [&](int a, int b) {
    return points_[a][axis] < points_[b][axis] ||
           (points_[a][axis] == points_[b][axis] && a < b);
  });
  const auto middle = slots.begin() + static_cast<std::ptrdiff_t>(slots.size() / 2);
  const int id = *middle;
  const int left = build({slots.begin(), middle});
  const int right = build({middle + 1, slots.end()});
  nodes_[id].axis = axis;
  nodes_[id].left = left;
  nodes_[id].right = right;
  update(id);
  return id;
}

void IkdTree::collect(int id, std::vector<int>& found) const {
  if (id == kNone || nodes_[id].gone) return;
  if (!nodes_[id].deleted) found.push_back(id);
  collect(nodes_[id].left, found);
  collect(nodes_[id].right, found);
}

std::vector<int> IkdTree::within(const Vec3& low, const Vec3& high) const {
  std::vector<int> found;
  collect(root_, low, high, found);
  return found;
}

void IkdTree::collect(int id, const Vec3& low, const Vec3& high, std::vector<int>& found) const {
  if (id == kNone || nodes_[id].gone || !meets(id, low, high)) return;
  if (!nodes_[id].deleted && inside(points_[id], low, high)) found.push_back(id);
  collect(nodes_[id].left, low, high, found);
  collect(nodes_[id].right, low, high, found);
}

std::vector<Neighbor> IkdTree::nearest(const Vec3& query, int k, double radius) const {
  std::vector<Neighbor> best;
  best.reserve(k + 1);
  const double limit = radius * radius;
  if (size() > 0 && box_distance(root_, query) <= limit) search(root_, query, k, limit, best);
  return best;
}

double IkdTree::box_distance(int id, const Vec3& q) const {
  if (id == kNone || nodes_[id].gone) return std::numeric_limits<double>::infinity();
  Vec3 outside;
  for (int k = 0; k < 3; ++k) {
    outside[k] = std::max(std::max(nodes_[id].low[k] - q[k], q[k] - nodes_[id].high[k]), 0.0);
  }
  return outside[0] * outside[0] + outside[1] * outside[1] + outside[2] * outside[2];
}

void IkdTree::search(int id, const Vec3& q, int k, double limit,
                     std::vector<Neighbor>& best) const {
  const Node& node = nodes_[id];
  if (!node.deleted) {
    const Neighbor found{id, square(points_[id], q)};
    if (found.square <= limit) keep_nearest(best, found, k);
  }
  std::array<std::pair<double, int>, 2> children{
      std::pair{box_distance(node.left, q), node.left},
      std::pair{box_distance(node.right, q), node.right}};
  if (children[1].first < children[0].first) std::swap(children[0], children[1]);
  for (const auto& [distance, child] : children) {
    const double worst = static_cast<int>(best.size()) == k ? best.back().square : limit;
    if (distance <= worst && distance < std::numeric_limits<double>::infinity()) {
      search(child, q, k, limit, best);
    }
  }
}

}  // namespace slam::core
