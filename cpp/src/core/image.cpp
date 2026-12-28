#include "slam/core/image.hpp"

#include <algorithm>
#include <cmath>

namespace slam::core {

namespace {

// Resolution of the integer weights of a Gaussian window.
constexpr double kUnit = 1024.0;

Image along(const Image& image, const std::vector<int>& window, bool rows) {
  Image out(image.rows, image.cols);
  const int last = (rows ? image.cols : image.rows) - 1;
  for (int r = 0; r < image.rows; ++r) {
    for (int c = 0; c < image.cols; ++c) {
      const int at = rows ? c : r;
      double sum = static_cast<double>(window[0]) * image.at(r, c);
      for (int k = 1; k < static_cast<int>(window.size()); ++k) {
        const int low = std::max(at - k, 0), high = std::min(at + k, last);
        const double before = rows ? image.at(r, low) : image.at(low, c);
        const double after = rows ? image.at(r, high) : image.at(high, c);
        sum += static_cast<double>(window[static_cast<size_t>(k)]) * (before + after);
      }
      out.at(r, c) = sum;
    }
  }
  return out;
}

}  // namespace

std::vector<int> gaussian_window(double sigma) {
  if (sigma <= 0.0) return {1};
  const int radius = static_cast<int>(std::ceil(3.0 * sigma));
  std::vector<int> out;
  for (int k = 0; k <= radius; ++k) {
    const double weight = std::exp(-static_cast<double>(k * k) / (2.0 * sigma * sigma));
    out.push_back(static_cast<int>(std::floor(kUnit * weight + 0.5)));
  }
  return out;
}

Image smoothed(const Image& image, const std::vector<int>& window) {
  int sides = 0;
  for (size_t k = 1; k < window.size(); ++k) sides += window[k];
  const double total = static_cast<double>(window[0] + 2 * sides);
  Image out = along(along(image, window, true), window, false);
  for (double& x : out.data) x /= total * total;
  return out;
}

double to_byte(double value) {
  return std::min(255.0, std::max(0.0, std::floor(value + 0.5)));
}

double bilinear(const Image& image, double u, double v) {
  const double x = std::min(std::max(u - 0.5, 0.0), static_cast<double>(image.cols - 1));
  const double y = std::min(std::max(v - 0.5, 0.0), static_cast<double>(image.rows - 1));
  const int c = static_cast<int>(std::floor(x)), r = static_cast<int>(std::floor(y));
  const int c1 = std::min(c + 1, image.cols - 1), r1 = std::min(r + 1, image.rows - 1);
  const double a = x - c, b = y - r;
  const double top = image.at(r, c) + a * (image.at(r, c1) - image.at(r, c));
  const double low = image.at(r1, c) + a * (image.at(r1, c1) - image.at(r1, c));
  return top + b * (low - top);
}

Image resized(const Image& image, int width, int height) {
  Image out(height, width);
  const double to_u = static_cast<double>(image.cols) / static_cast<double>(width);
  const double to_v = static_cast<double>(image.rows) / static_cast<double>(height);
  for (int r = 0; r < height; ++r) {
    for (int c = 0; c < width; ++c) {
      out.at(r, c) = to_byte(bilinear(image, (c + 0.5) * to_u, (r + 0.5) * to_v));
    }
  }
  return out;
}

std::vector<Image> pyramid(const Image& image, int levels, double scale) {
  std::vector<Image> out{image};
  double factor = 1.0;
  for (int level = 1; level < levels; ++level) {
    factor *= scale;
    const int width = static_cast<int>(std::floor(static_cast<double>(image.cols) / factor + 0.5));
    const int height = static_cast<int>(std::floor(static_cast<double>(image.rows) / factor + 0.5));
    out.push_back(resized(out.back(), width, height));
  }
  return out;
}

}  // namespace slam::core
