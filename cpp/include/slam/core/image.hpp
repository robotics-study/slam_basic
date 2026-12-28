#pragma once

// Small grayscale images: smoothing, sampling and pyramids. C++ mirror of
// python/slam/core/image.py, same operation order.
//
// Values are 0 ... 255. Pixel (r, c) covers the square [c, c + 1) x [r, r + 1) of the image
// plane, so its center has the coordinates u = c + 0.5, v = r + 0.5. Filter weights are
// integers and pixels are bytes, so every sum is exact and the languages agree bit by bit.

#include <cstddef>
#include <vector>

namespace slam::core {

struct Image {
  int rows = 0;
  int cols = 0;
  std::vector<double> data;  // row by row

  Image() = default;
  Image(int rows_, int cols_, double value = 0.0)
      : rows(rows_),
        cols(cols_),
        data(static_cast<size_t>(rows_) * static_cast<size_t>(cols_), value) {}

  double& at(int r, int c) { return data[index(r, c)]; }
  double at(int r, int c) const { return data[index(r, c)]; }

 private:
  size_t index(int r, int c) const {
    return static_cast<size_t>(r) * static_cast<size_t>(cols) + static_cast<size_t>(c);
  }
};

// Integer weights w[0] ... w[r] at the distances 0 ... r from the center, r = ceil(3 sigma),
// proportional to a Gaussian up to rounding.
std::vector<int> gaussian_window(double sigma);

// The weighted mean over the window, columns after rows. Beyond the border the image
// continues with its border value.
Image smoothed(const Image& image, const std::vector<int>& window);

// Rounded to the nearest integer in 0 ... 255.
double to_byte(double value);

// Value at the image coordinates (u, v), constant beyond the outermost centers.
double bilinear(const Image& image, double u, double v);

// The image sampled at the pixel centers of a smaller one, as bytes.
Image resized(const Image& image, int width, int height);

// Level 0 is the image; each further level is smaller by the factor `scale`.
std::vector<Image> pyramid(const Image& image, int levels, double scale);

}  // namespace slam::core
