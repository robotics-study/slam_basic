#pragma once

// Localization from bearings to known landmarks, the example problem of the page
// "Nonlinear Least Squares". C++ mirror of
// python/slam/foundations/nonlinear_least_squares.py, same operation order.
//
// The unknown is one position (x, y). The heading is known, so the direction to a
// landmark is given in the world frame and e = wrap(z - atan2(l_y - y, l_x - x)).

#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::foundations {

// Measured minus predicted bearing of one landmark, weighted by 1 / sigma^2.
core::Residual bearing_residual(const core::Point& landmark, double z, double sigma);

// F at one position: the surface that the iterations descend.
double bearing_cost(const core::Point& position, const std::vector<core::Point>& landmarks,
                    const std::vector<double>& bearings, double sigma);

// Iterate from `start`; the history of the result holds every tried position. Throws
// std::invalid_argument when the numbers of landmarks and bearings differ.
core::Result localize_from_bearings(const std::vector<core::Point>& landmarks,
                                    const std::vector<double>& bearings, double sigma,
                                    const core::Point& start, const core::Options& options = {});

}  // namespace slam::foundations
