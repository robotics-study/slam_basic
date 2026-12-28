#pragma once

// A wall in a planar scan with outliers, the example problem of the page "RANSAC". C++
// mirror of python/slam/visual_geometry/line_fitting.py, same operation order.
//
// A line is (nx, ny, d) with a unit normal and n . p = d. Least squares over all points is
// the right estimator for Gaussian errors, and a single distant point can turn it by any
// amount.

#include <optional>
#include <utility>
#include <vector>

#include "slam/core/ransac.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_geometry {

using Line = core::Vec3;

double distance(const Line& line, const core::Point& p);
// nullopt when the points coincide.
std::optional<Line> line_through(const core::Point& p, const core::Point& q);
// Total least squares: the line through the centroid whose normal is the direction in
// which the points vary least. Needs two distinct points.
Line fit_line(const std::vector<core::Point>& points);

// The least-squares line of the consensus set, and the search that found the set.
std::optional<std::pair<Line, core::RansacResult<Line>>> ransac_line(
    const std::vector<core::Point>& points, double threshold, core::Rng& rng,
    double confidence = 0.99, int max_trials = 1000);

// `count` points: the first `outliers` uniform in the box from `low` to `high`, the rest on
// the wall from start to end with Gaussian errors perpendicular to it.
std::vector<core::Point> wall_scan(const core::Point& start, const core::Point& end, int count,
                                   int outliers, double sigma, const core::Point& low,
                                   const core::Point& high, core::Rng& rng);

}  // namespace slam::visual_geometry
