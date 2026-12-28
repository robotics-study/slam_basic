#include "slam/graph_based/branch_and_bound.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/geometry.hpp"

namespace slam::graph_based {

using namespace slam::core;

double ScorePyramid::Level::at(int r, int c) const {
  if (r < 0 || r >= height || c < 0 || c >= width) return kPMin;
  return values[static_cast<size_t>(r) * static_cast<size_t>(width) + static_cast<size_t>(c)];
}

ScorePyramid::ScorePyramid(const Submap& submap, int depth) {
  int r0 = submap.height(), r1 = 0, c0 = submap.width(), c1 = 0;
  for (int r = 0; r < submap.height(); ++r) {
    for (int c = 0; c < submap.width(); ++c) {
      if (!submap.known(r, c)) continue;
      r0 = std::min(r0, r);
      r1 = std::max(r1, r + 1);
      c0 = std::min(c0, c);
      c1 = std::max(c1, c + 1);
    }
  }
  Level base{r0, c0, r1 - r0, c1 - c0, {}};
  for (int r = r0; r < r1; ++r) {
    for (int c = c0; c < c1; ++c) base.values.push_back(submap.at(r, c));
  }
  levels_.push_back(std::move(base));
  for (int h = 0; h < depth; ++h) {
    const int w = 1 << h;
    const Level& below = levels_.back();
    // Blocks that start up to w cells before the known part still reach into it.
    Level level{below.row0 - w, below.col0 - w, below.height + w, below.width + w, {}};
    for (int r = -w; r < below.height; ++r) {
      for (int c = -w; c < below.width; ++c) {
        level.values.push_back(std::max(std::max(below.at(r, c), below.at(r, c + w)),
                                        std::max(below.at(r + w, c), below.at(r + w, c + w))));
      }
    }
    levels_.push_back(std::move(level));
  }
}

double ScorePyramid::score(int h, const std::vector<Cell>& cells, int di, int dj) const {
  const Level& level = levels_[static_cast<size_t>(h)];
  const int r0 = level.row0 - di;
  const int c0 = level.col0 - dj;
  double total = 0.0;
  for (const Cell& cell : cells) total += level.at(cell.row - r0, cell.col - c0);
  return total;
}

int Window::cells() const { return static_cast<int>(std::ceil(xy / resolution)); }

double Window::angle_step(const std::vector<Point>& scan) const {
  double far = 0.0;
  for (const Point& z : scan) far = std::max(far, z.x * z.x + z.y * z.y);
  return std::acos(1.0 - resolution * resolution / (2.0 * far));
}

std::optional<Match> search(const Submap& submap, const ScorePyramid& pyramid,
                            const std::vector<Point>& scan, const Pose& guess, const Window& window,
                            double min_score) {
  struct Node {
    double bound;
    int h, a, i, j;
  };
  const double step = window.angle_step(scan);
  const int turns = static_cast<int>(std::ceil(window.theta / step));
  const int reach = window.cells();
  std::vector<Pose> poses;
  std::vector<std::vector<Cell>> cells;
  for (int a = -turns; a <= turns; ++a) {
    const Pose pose{guess.x, guess.y, guess.theta + static_cast<double>(a) * step};
    std::vector<Cell> under;
    for (const Point& z : scan) {
      const Point p = robot_to_world(z, pose);
      under.push_back(submap.world_to_cell(p.x, p.y));
    }
    poses.push_back(pose);
    cells.push_back(std::move(under));
  }

  int evaluations = 0;
  double best = min_score * static_cast<double>(scan.size());
  std::optional<Node> found;
  std::vector<Node> stack;
  // Bounds the nodes and puts the most promising one on top of the stack.
  const auto push = [&](std::vector<Node> nodes) {
    for (Node& n : nodes) n.bound = pyramid.score(n.h, cells[static_cast<size_t>(n.a)], n.i, n.j);
    evaluations += static_cast<int>(nodes.size());
    std::stable_sort(nodes.begin(), nodes.end(),
                     [](const Node& p, const Node& q) { return p.bound > q.bound; });
    stack.insert(stack.end(), nodes.rbegin(), nodes.rend());
  };

  const int root = 1 << pyramid.depth();
  std::vector<Node> roots;
  for (int a = 0; a < static_cast<int>(poses.size()); ++a) {
    for (int i = -reach; i <= reach; i += root) {
      for (int j = -reach; j <= reach; j += root) roots.push_back({0.0, pyramid.depth(), a, i, j});
    }
  }
  push(std::move(roots));
  while (!stack.empty()) {
    const Node node = stack.back();
    stack.pop_back();
    if (node.bound <= best) continue;
    if (node.h == 0) {
      best = node.bound;
      found = node;
      continue;
    }
    const int half = 1 << (node.h - 1);
    std::vector<Node> children;
    for (int di : {0, half}) {
      for (int dj : {0, half}) {
        if (node.i + di <= reach && node.j + dj <= reach) {
          children.push_back({0.0, node.h - 1, node.a, node.i + di, node.j + dj});
        }
      }
    }
    push(std::move(children));
  }

  if (!found) return std::nullopt;
  // A shift by one row down is a shift by one cell toward smaller y.
  const Pose pose{guess.x + static_cast<double>(found->j) * submap.resolution(),
                  guess.y - static_cast<double>(found->i) * submap.resolution(),
                  poses[static_cast<size_t>(found->a)].theta};
  const int side = 2 * reach + 1;
  return Match{pose, best / static_cast<double>(scan.size()), evaluations,
               static_cast<int>(poses.size()) * side * side};
}

}  // namespace slam::graph_based
