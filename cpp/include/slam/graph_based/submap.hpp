#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

// Submaps of Cartographer (Hess, Kohler, Rapp & Andor, ICRA 2016): a probability grid built
// from a few consecutive scans, and the least squares problem that aligns a scan with it.
// The C++ mirror of python/slam/graph_based/submap.py.
//
// - FRAME: the frame of a submap is the pose of its first scan. The grid is a square around
//   it, so nothing in the grid depends on where the submap lies in the world. A later
//   correction of the trajectory moves the submap as a rigid body.
// - UPDATE: every cell is updated at most once per scan. Cells with an end point are hits,
//   all other cells on a beam are misses. The odds are multiplied (log-odds are added) and
//   the probability is clamped to [kPMin, kPMax].
// - LOOKUP between the cell centers is bicubic, which makes the residual differentiable.
//   A cell that no beam has reached counts as kPMin.

namespace slam::graph_based {

inline constexpr double kPMin = 0.1;
inline constexpr double kPMax = 0.97;

double log_odds(double p);

// A probability grid of size x size cells centered on the pose of its first scan.
class Submap final : public slam::core::ScanGrid {
 public:
  Submap(int first, double resolution, double half_extent);

  // Row 0 is the edge with the largest y, as in every grid of the site.
  int width() const override { return size_; }
  int height() const override { return size_; }
  double resolution() const override { return resolution_; }
  std::array<double, 2> origin() const override { return {-half_, -half_}; }
  bool in_bounds(int row, int col) const override {
    return 0 <= row && row < size_ && 0 <= col && col < size_;
  }
  bool occupied(int row, int col) const override { return at(row, col) > 0.5; }
  slam::core::Point cell_to_world(int row, int col) const override;
  slam::core::Cell world_to_cell(double x, double y) const override;

  // One scan taken at `pose` (submap frame). `hit` and `miss` are log-odds.
  void insert(const slam::core::Pose& pose, const std::vector<slam::core::Point>& scan, double hit,
              double miss);

  double at(int row, int col) const {
    return in_bounds(row, col) ? probability_[index(row, col)] : kPMin;
  }
  bool known(int row, int col) const { return known_[index(row, col)] != 0; }
  // Bicubic interpolation M(x, y) and its derivatives by x and y.
  std::array<double, 3> smooth(double x, double y) const;

  int first() const { return first_; }  // the node whose pose is the frame of this submap
  int scans() const { return scans_; }

 private:
  size_t index(int row, int col) const {
    return static_cast<size_t>(row) * static_cast<size_t>(size_) + static_cast<size_t>(col);
  }
  void add(size_t k, double evidence);

  int first_;
  int scans_ = 0;
  int size_;
  double resolution_;
  double half_;
  std::vector<double> log_odds_;
  std::vector<char> known_;
  std::vector<double> probability_;
};

// 1 - M(T h) for one end point h: zero if the map is certain of a wall there. The residual
// keeps a reference to the submap.
slam::core::Residual occupied_space_residual(const Submap& submap, const slam::core::Point& z,
                                             const slam::core::Matrix& information);

// The pose near `guess` that puts the end points on the walls of the submap. The prior with
// the information `prior` decides the directions in which the scan says nothing.
slam::core::Pose match(const Submap& submap, const std::vector<slam::core::Point>& scan,
                       const slam::core::Pose& guess, const slam::core::Matrix& prior,
                       double sigma);

}  // namespace slam::graph_based
