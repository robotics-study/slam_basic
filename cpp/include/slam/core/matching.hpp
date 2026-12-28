#pragma once

// Pairs of binary descriptors that show the same point, found by the Hamming distance. C++
// mirror of python/slam/core/matching.py.
//
// `nearest` compares every query with every train descriptor. `match` keeps the pairs that
// pass three tests: an upper bound on the distance, the ratio to the second nearest
// descriptor (Lowe, IJCV 60(2), 2004), and mutual agreement of both directions. All
// comparisons are made on integers, so every language returns the same pairs.

#include <vector>

#include "slam/core/types.hpp"

namespace slam::core {

// Larger than every distance: stands for "there is no second descriptor".
inline constexpr int kNoNeighbor = kDescriptorBits + 1;

struct Match {
  int query = 0;               // index in the query list
  int train = 0;               // index of the nearest train descriptor
  int distance = kNoNeighbor;  // differing bits between the two
  int second = kNoNeighbor;    // distance to the second nearest train descriptor
};

// For every query descriptor the nearest train descriptor; the first one on a tie. Empty
// when `train` is empty.
std::vector<Match> nearest(const std::vector<Descriptor>& query,
                           const std::vector<Descriptor>& train);

// The nearest neighbors with distance <= max_distance and distance < ratio * second, in the
// order of the queries. `mutual` also requires that the query is the nearest neighbor of
// its train descriptor. ratio > 1 switches the ratio test off.
std::vector<Match> match(const std::vector<Descriptor>& query, const std::vector<Descriptor>& train,
                         int max_distance = 64, double ratio = 0.8, bool mutual = true);

}  // namespace slam::core
