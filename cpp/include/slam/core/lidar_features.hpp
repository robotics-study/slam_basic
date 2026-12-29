#pragma once

#include <vector>

#include "slam/core/alignment.hpp"
#include "slam/core/kdtree.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Edge and plane features of a LiDAR scan, and the lines and planes of a map of such features.
// Mirrors python/slam/core/lidar_features.py, where the selection (Zhang & Singh, LOAM, RSS
// 2014) is described.

using Cloud = std::vector<Vec3>;

// Indices into the returns of a scan, ascending. `edges` and `planes` are the few returns that
// are aligned. `edge_targets` and `plane_targets` are the larger sets that the next sweep is
// paired with and that the map consists of.
struct Features {
  std::vector<int> edges, planes, edge_targets, plane_targets;
  std::vector<double> curvature;
  std::vector<bool> ground;
};

// |sum over j of (x_i - x_j)| / (2 window |x_i|) with j over the `window` returns on either side
// on the same ring; -1 where a side has fewer returns.
std::vector<double> curvature(const Cloud& points, const std::vector<int>& ring, int window);

// The `window` returns on the far side of every step in range. Behind an occlusion border the
// end of the visible surface moves with the sensor, and on a surface almost parallel to the beam
// the steps are large as well.
std::vector<bool> unreliable(const Cloud& points, const std::vector<int>& ring, int window);

// Select the features of a scan. Of the plane targets, every ring keeps one in each cube of
// edge `spacing`: the normal of a plane through three close points is mostly noise. With
// `ground`, planes are taken from it only and edges from the other returns only.
Features extract(const Cloud& points, const std::vector<int>& ring, int window, double threshold,
                 double spacing, const std::vector<bool>* ground = nullptr);

// The error y - q of a transformed point, with the projector onto the directions that count.
struct Pair {
  int who = 0;  // row of the feature
  Vec3 q{};
  Symmetric projector{};
};

// The map points that a line or a plane is fitted to.
struct Neighborhood {
  int count = 5;
  double radius = 1.0;   // largest distance of a point from the feature
  double spread = 0.01;  // variance across the plane (m^2) from which there is no plane
};

// Lines or planes fitted to the nearest map points.
std::vector<Pair> map_pairs(const Cloud& y, const NearestPoints& tree, bool line,
                            const Neighborhood& near = {});
// I - u u^T for a unit vector u.
Symmetric line_projector(const Vec3& u);

}  // namespace slam::core
