#pragma once

#include <vector>

#include "slam/core/kdtree.hpp"

namespace slam::core {

// An incremental k-d tree for the point map of LiDAR odometry (Cai, Xu & Zhang, ikd-Tree, arXiv
// 2021; Xu et al., FAST-LIO2, T-RO 38(4), 2022). Mirrors python/slam/core/ikdtree.py, where the
// structure is described. Points are addressed by their slot, the index in points(). The slot of
// a deleted point is used again after the rebuild that removes it.
class IkdTree final : public NearestPoints {
 public:
  explicit IkdTree(const std::vector<Vec3>& points = {}, double balance = 0.6,
                   double deletion = 0.5);

  // The points that are not deleted.
  int size() const;
  int height() const { return height(root_); }
  // Points in all rebuilt subtrees so far.
  int rebuilt() const { return rebuilt_; }
  // The slots of the points that are not deleted, ascending.
  std::vector<int> slots() const;
  const std::vector<Vec3>& points() const override { return points_; }

  void insert(const Vec3& point);
  // Of the points in the cube of edge `edge` that contains `point`, keep the one nearest to its
  // center. Returns whether that is the new one.
  bool insert_downsampled(const Vec3& point, double edge);
  // Delete every point p with low <= p < high in all coordinates.
  void delete_box(const Vec3& low, const Vec3& high);

  std::vector<int> within(const Vec3& low, const Vec3& high) const;
  std::vector<Neighbor> nearest(const Vec3& query, int k, double radius) const override;

 private:
  struct Node {
    int axis = 0;
    int left = -1, right = -1;
    int size = 1, invalid = 0;  // nodes of the subtree, and the deleted ones among them
    bool deleted = false;       // the point of this node
    bool gone = false;          // the whole subtree
    bool push = false;          // the children do not know yet that they are gone
    Vec3 low{}, high{};         // bounding box of the points that are left
  };

  int slot(const Vec3& point);
  void update(int node);
  void hand_down(int node);
  void mark_gone(int node);
  int insert(int node, int slot, int axis);
  int remove(int node, const Vec3& low, const Vec3& high);
  bool meets(int node, const Vec3& low, const Vec3& high) const;
  int rebalanced(int node);
  void flatten(int node, std::vector<int>& valid);
  int build(std::vector<int> slots);
  int height(int node) const;
  void collect(int node, std::vector<int>& found) const;
  void collect(int node, const Vec3& low, const Vec3& high, std::vector<int>& found) const;
  // Squared distance to the bounding box; infinite where no point is left.
  double box_distance(int node, const Vec3& query) const;
  void search(int node, const Vec3& query, int k, double limit, std::vector<Neighbor>& best) const;

  double balance_, deletion_;
  std::vector<Vec3> points_;
  std::vector<Node> nodes_;  // node i holds point i
  std::vector<int> free_;
  int rebuilt_ = 0;
  int root_ = -1;
};

}  // namespace slam::core
