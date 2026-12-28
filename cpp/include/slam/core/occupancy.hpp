#pragma once

#include <vector>

#include "slam/core/types.hpp"

// Which grid cells a laser beam passes, for every algorithm that builds an occupancy grid.

namespace slam::core {

// Cells entered along the CLOSED segment from_pt → to_pt, in traversal order —
// the last one is the endpoint's cell (the "hit"). Fixed DDA arithmetic mirrors
// core/sim raycast's step rule on the raw segment vector (no angle roundtrip):
// tMax starts at the ray parameter of the next grid-line crossing and advances by
// res/|d|; an axis with delta 0 never steps; a tie (tMaxX == tMaxY) takes Y.
std::vector<Cell> cells_along(const ScanGrid& grid, Point from_pt, Point to_pt);

// Add the evidence of one scan to the row-major log-odds `field`: +logit for the cell of an
// end point, -logit for every cell before it. Returns the touched cells with their new
// values, row-major.
std::vector<CellProb> add_scan(std::vector<double>& field, const ScanGrid& grid, const Pose& pose,
                               const std::vector<Point>& scan, double logit);

}  // namespace slam::core
