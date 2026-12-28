#pragma once

#include <array>
#include <utility>
#include <vector>

#include "slam/core/types.hpp"

// Operations on a weighted particle set that every particle filter of this repo shares. All
// sums run over ascending particle index, as in python/slam/core/particles.py.

namespace slam::core {

// N_eff = 1/Σw² of normalized weights: M if they are equal, 1 if one particle has all.
double effective_sample_size(const std::vector<double>& weights);

// Systematic (low-variance) resampling: the ancestor of every new particle. `uniform` in
// [0, 1) is the only random number.
std::vector<int> systematic(const std::vector<double>& weights, double uniform);

// Weighted mean, with the circular mean for the heading, and standard deviations.
std::pair<Pose, std::array<double, 3>> pose_statistics(const std::vector<Pose>& poses,
                                                       const std::vector<double>& weights);

}  // namespace slam::core
