#pragma once

#include <limits>
#include <vector>

#include "slam/core/types.hpp"

namespace slam::core {

// Nearest neighbors among 3D points, and thinning of a point cloud. Mirrors
// python/slam/core/kdtree.py. A k-d tree (Bentley, CACM 18(9), 1975) halves the points at
// the median of the axis along which they spread most. A query descends to the leaf that
// contains it and then visits the other side of a split only if the splitting plane is not
// farther than the k-th neighbor found so far.
//
// Neighbors are ordered by (squared distance, index). The answer therefore does not depend on
// the shape of the tree.
struct Neighbor {
  int index = 0;
  double square = 0.0;  // squared distance
};

inline bool closer(const Neighbor& a, const Neighbor& b) {
  return a.square < b.square || (a.square == b.square && a.index < b.index);
}

// Add a candidate to the at most `k` neighbors found so far, which are sorted.
void keep_nearest(std::vector<Neighbor>& best, const Neighbor& found, int k);

// A set of points that answers nearest-neighbor queries.
class NearestPoints {
 public:
  virtual ~NearestPoints() = default;

  virtual const std::vector<Vec3>& points() const = 0;

  // The k nearest points within `radius` (inclusive), nearest first; fewer when the radius
  // holds fewer.
  virtual std::vector<Neighbor> nearest(const Vec3& query, int k, double radius) const = 0;
};

class KdTree final : public NearestPoints {
 public:
  explicit KdTree(std::vector<Vec3> points = {});

  const std::vector<Vec3>& points() const override { return points_; }

  std::vector<Neighbor> nearest(
      const Vec3& query, int k = 1,
      double radius = std::numeric_limits<double>::infinity()) const override;

 private:
  struct Node {
    int axis = -1;  // -1: leaf
    double split = 0.0;
    int begin = 0, end = 0;     // points of a leaf, as a range of order_
    int left = -1, right = -1;  // children of an inner node
  };

  int build(int begin, int end);
  void search(int node, const Vec3& query, int k, double limit, std::vector<Neighbor>& best) const;

  std::vector<Vec3> points_;
  std::vector<int> order_;
  std::vector<Node> nodes_;
};

// Indices, ascending, of the first point in every occupied cube of edge `size`.
std::vector<int> voxel_filter(const std::vector<Vec3>& points, double size);

}  // namespace slam::core
