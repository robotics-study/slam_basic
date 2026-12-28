#include "slam/visual_geometry/corner_detection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace slam::visual_geometry {

using core::Image;

std::pair<Image, Image> gradients(const Image& image) {
  Image gx(image.rows, image.cols), gy(image.rows, image.cols);
  for (int r = 0; r < image.rows; ++r) {
    for (int c = 0; c < image.cols; ++c) {
      if (c > 0 && c + 1 < image.cols) gx.at(r, c) = 0.5 * (image.at(r, c + 1) - image.at(r, c - 1));
      if (r > 0 && r + 1 < image.rows) gy.at(r, c) = 0.5 * (image.at(r + 1, c) - image.at(r - 1, c));
    }
  }
  return {std::move(gx), std::move(gy)};
}

StructureTensor structure_tensor(const Image& image, double sigma) {
  const auto [gx, gy] = gradients(image);
  Image xx(image.rows, image.cols), xy(image.rows, image.cols), yy(image.rows, image.cols);
  for (size_t i = 0; i < image.data.size(); ++i) {
    xx.data[i] = gx.data[i] * gx.data[i];
    xy.data[i] = gx.data[i] * gy.data[i];
    yy.data[i] = gy.data[i] * gy.data[i];
  }
  const std::vector<int> window = core::gaussian_window(sigma);
  return {smoothed(xx, window), smoothed(xy, window), smoothed(yy, window)};
}

std::pair<Image, Image> eigenvalues(const StructureTensor& tensor) {
  Image low(tensor.xx.rows, tensor.xx.cols), high = low;
  for (size_t i = 0; i < low.data.size(); ++i) {
    const double mean = 0.5 * (tensor.xx.data[i] + tensor.yy.data[i]);
    const double half = 0.5 * (tensor.xx.data[i] - tensor.yy.data[i]);
    const double root = std::sqrt(half * half + tensor.xy.data[i] * tensor.xy.data[i]);
    low.data[i] = mean - root;
    high.data[i] = mean + root;
  }
  return {std::move(low), std::move(high)};
}

Image harris_response(const StructureTensor& tensor, double k) {
  Image out(tensor.xx.rows, tensor.xx.cols);
  for (size_t i = 0; i < out.data.size(); ++i) {
    const double xx = tensor.xx.data[i], xy = tensor.xy.data[i], yy = tensor.yy.data[i];
    const double trace = xx + yy;
    out.data[i] = xx * yy - xy * xy - k * (trace * trace);
  }
  return out;
}

Image fast_response(const Image& image, int arc) {
  Image out(image.rows, image.cols);
  std::array<double, 16> diff;
  for (int r = 3; r + 3 < image.rows; ++r) {
    for (int c = 3; c + 3 < image.cols; ++c) {
      for (size_t k = 0; k < 16; ++k) {
        diff[k] = image.at(r + kCircle[k][0], c + kCircle[k][1]) - image.at(r, c);
      }
      double best = 0.0;
      for (int start = 0; start < 16; ++start) {
        double brighter = std::numeric_limits<double>::infinity(), darker = brighter;
        for (int k = 0; k < arc; ++k) {
          const double d = diff[static_cast<size_t>((start + k) % 16)];
          brighter = std::min(brighter, d);
          darker = std::min(darker, -d);
        }
        best = std::max(best, std::max(brighter, darker));
      }
      out.at(r, c) = best;
    }
  }
  return out;
}

std::vector<RowCol> local_maxima(const Image& response, double threshold, int margin) {
  std::vector<RowCol> out;
  for (int r = margin; r < response.rows - margin; ++r) {
    for (int c = margin; c < response.cols - margin; ++c) {
      const double x = response.at(r, c);
      bool keep = x > threshold;
      for (int dr = -1; keep && dr <= 1; ++dr) {
        for (int dc = -1; keep && dc <= 1; ++dc) {
          if (dr == 0 && dc == 0) continue;
          const double other = response.at(r + dr, c + dc);
          keep = dr < 0 || (dr == 0 && dc < 0) ? x > other : x >= other;
        }
      }
      if (keep) out.push_back({r, c});
    }
  }
  return out;
}

std::vector<RowCol> strongest(std::vector<RowCol> points, const Image& response, int count) {
  std::stable_sort(points.begin(), points.end(), [&](const RowCol& a, const RowCol& b) {
    return response.at(a.row, a.col) > response.at(b.row, b.col);
  });
  if (static_cast<int>(points.size()) > count) points.resize(static_cast<size_t>(count));
  return points;
}

std::vector<double> scale_response(const Image& image, int row, int col,
                                   const std::vector<double>& sigmas) {
  std::vector<double> out;
  for (double sigma : sigmas) {
    const Image s = smoothed(image, core::gaussian_window(sigma));
    const double around =
        (s.at(row, col - 1) + s.at(row, col + 1)) + (s.at(row - 1, col) + s.at(row + 1, col));
    out.push_back(sigma * sigma * (around - 4.0 * s.at(row, col)));
  }
  return out;
}

}  // namespace slam::visual_geometry
