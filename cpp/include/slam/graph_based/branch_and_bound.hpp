#pragma once

#include <optional>
#include <vector>

#include "slam/core/types.hpp"
#include "slam/graph_based/submap.hpp"

// Branch-and-bound scan matching (Hess, Kohler, Rapp & Andor, ICRA 2016): the best pose of a
// scan in a window around a guess, without scoring every candidate. The C++ mirror of
// python/slam/graph_based/branch_and_bound.py.
//
// A candidate is a rotation and a shift by whole cells. Its score is the sum over the end
// points of the probability in the cell each one falls into. A node of height h stands for
// 2^h x 2^h shifts, and its bound replaces every term by the maximum over the cells
// which that end point visits under these shifts. These maxima are computed once per
// submap and height, so a bound costs as much as the score of one candidate. At height 0
// the bound is the score.
//
// The bound holds for the rounded sums too: both sums run over the end points in the same
// order, and rounding to nearest preserves the order of two sums whose terms are ordered.

namespace slam::graph_based {

// Level h holds in (r, c) the maximum of the submap over the 2^h x 2^h cells that start at
// (r, c). The levels cover the known part of the submap; everything else is kPMin.
class ScorePyramid {
 public:
  ScorePyramid(const Submap& submap, int depth);

  int depth() const { return static_cast<int>(levels_.size()) - 1; }
  // Sum over the end points, shifted by (di, dj) cells, of level h.
  double score(int h, const std::vector<slam::core::Cell>& cells, int di, int dj) const;

 private:
  struct Level {
    int row0, col0, height, width;
    std::vector<double> values;
    double at(int r, int c) const;  // kPMin outside
  };
  std::vector<Level> levels_;
};

// Half the size of the search window and the size of its steps.
struct Window {
  double xy;
  double theta;
  double resolution;

  int cells() const;
  // The rotation that moves the farthest end point by one cell.
  double angle_step(const std::vector<slam::core::Point>& scan) const;
};

struct Match {
  slam::core::Pose pose;
  double score;     // mean probability under the end points
  int evaluations;  // scores and bounds computed
  int candidates;   // size of the window
};

// The candidate with the largest score, or nullopt if no score exceeds `min_score`.
// Depth-first, the child with the larger bound first; ties keep the order of the children.
std::optional<Match> search(const Submap& submap, const ScorePyramid& pyramid,
                            const std::vector<slam::core::Point>& scan,
                            const slam::core::Pose& guess, const Window& window, double min_score);

}  // namespace slam::graph_based
