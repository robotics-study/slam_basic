#pragma once

// Detectors of image points that can be found again, the page "Feature Detection,
// Description and Matching". C++ mirror of python/slam/visual_geometry/corner_detection.py,
// same operation order.
//
// The structure tensor sums the products of the image gradient over a window. Its two
// eigenvalues tell flat regions, edges and corners apart (Harris & Stephens, Alvey 1988;
// Shi & Tomasi, CVPR 1994). FAST compares a pixel with a circle of 16 pixels (Rosten &
// Drummond, ECCV 2006). The Laplacian of the smoothed image, multiplied by the variance of
// the smoothing, selects a scale (Lindeberg, IJCV 30(2), 1998).

#include <array>
#include <utility>
#include <vector>

#include "slam/core/image.hpp"

namespace slam::visual_geometry {

struct RowCol {
  int row = 0;
  int col = 0;
  bool operator==(const RowCol& o) const { return row == o.row && col == o.col; }
};

// The circle of radius 3 around a pixel, clockwise from the top.
inline constexpr std::array<std::array<int, 2>, 16> kCircle{{
    {-3, 0}, {-3, 1}, {-2, 2}, {-1, 3}, {0, 3}, {1, 3}, {2, 2}, {3, 1},
    {3, 0}, {3, -1}, {2, -2}, {1, -3}, {0, -3}, {-1, -3}, {-2, -2}, {-3, -1},
}};

// The entries of [[xx, xy], [xy, yy]] at every pixel.
struct StructureTensor {
  core::Image xx, xy, yy;
};

// Central differences along the columns (x) and the rows (y); 0 on the border.
std::pair<core::Image, core::Image> gradients(const core::Image& image);
// Weighted mean of g g^T over a Gaussian window with standard deviation sigma.
StructureTensor structure_tensor(const core::Image& image, double sigma);
// The smaller and the larger eigenvalue at every pixel.
std::pair<core::Image, core::Image> eigenvalues(const StructureTensor& tensor);
// det - k trace^2: positive at corners, negative on edges, near 0 in flat regions.
core::Image harris_response(const StructureTensor& tensor, double k = 0.04);

// The largest t such that `arc` contiguous pixels of the circle are all brighter than the
// center by at least t, or all darker by at least t. A pixel passes the segment test with
// the threshold t0 when its response exceeds t0. 0 within 3 pixels of the border.
core::Image fast_response(const core::Image& image, int arc = 9);

// Pixels above the threshold that no 8-neighbor exceeds, row by row. Among equal neighbors
// the first one is kept. `margin` >= 1 border pixels are left out.
std::vector<RowCol> local_maxima(const core::Image& response, double threshold, int margin = 1);
// The `count` points with the largest response, in descending order; the earlier point first
// on a tie.
std::vector<RowCol> strongest(std::vector<RowCol> points, const core::Image& response, int count);

// sigma^2 times the Laplacian of the image smoothed with sigma, at one pixel that is not on
// the border. Its extremum over sigma is the scale of the structure there.
std::vector<double> scale_response(const core::Image& image, int row, int col,
                                   const std::vector<double>& sigmas);

}  // namespace slam::visual_geometry
