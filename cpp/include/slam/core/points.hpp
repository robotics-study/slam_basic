#pragma once

#include <vector>

#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// 3D points of a scenario and their descriptors (spec/data_formats.md, "3D 점").
//
// Points are listed explicitly, drawn on the wall faces of the grid, or drawn in a box.
// They are properties of the world: their substreams do not depend on the trajectory.

// Distance of a wall point from its wall. On the wall itself the wall would hide it.
inline constexpr double kWallOffset = 0.01;

// World coordinates of every point; the index is the point id.
std::vector<Vec3> place_points(const PointsConfig& config, const ScanGrid& grid, long long seed);

// A uniformly random bit string: 8 words of 32 bits.
Descriptor draw_descriptor(Rng& rng);
std::vector<Descriptor> place_descriptors(size_t n_points, long long seed);

// Number of differing bits, the distance between binary descriptors.
int hamming(const Descriptor& a, const Descriptor& b);

}  // namespace slam::core
