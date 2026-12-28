#include "slam/visual_geometry/orb.hpp"

#include <cmath>

#include "slam/core/libm.hpp"
#include "slam/core/rng.hpp"
#include "slam/visual_geometry/corner_detection.hpp"

namespace slam::visual_geometry {

using core::Descriptor;
using core::Image;
using core::kDescriptorBits;
using core::kPi;

namespace {

constexpr int kMargin = kPatchRadius + 1;  // rounding a rotated offset can add a pixel
constexpr long long kPatternSeed = 2011;
constexpr double kPatternSigma = 31.0 / 5.0;
constexpr double kSmoothing = 2.0;
constexpr double kTensorSigma = 1.5;
constexpr double kFixed = 16384.0;

int nearest_int(double x) { return static_cast<int>(std::floor(x + 0.5)); }

const std::vector<std::vector<TestPair>>& patterns() {
  static const std::vector<std::vector<TestPair>> all = [] {
    const std::vector<TestPair> upright = brief_pattern();
    std::vector<std::vector<TestPair>> out;
    for (int turn = 0; turn < kAngleBins; ++turn) out.push_back(rotated_pattern(upright, turn));
    return out;
  }();
  return all;
}

}  // namespace

std::vector<TestPair> brief_pattern() {
  core::Rng rng(kPatternSeed);
  std::vector<TestPair> out;
  for (int k = 0; k < kDescriptorBits; ++k) {
    TestPair pair{};
    for (size_t end = 0; end < 4; end += 2) {
      do {
        pair[end] = nearest_int(rng.gaussian(0.0, kPatternSigma));
        pair[end + 1] = nearest_int(rng.gaussian(0.0, kPatternSigma));
      } while (pair[end] * pair[end] + pair[end + 1] * pair[end + 1] >
               (kPatchRadius - 1) * (kPatchRadius - 1));
    }
    out.push_back(pair);
  }
  return out;
}

std::vector<TestPair> rotated_pattern(const std::vector<TestPair>& pattern, int turn) {
  const double angle = 2.0 * kPi * static_cast<double>(turn) / static_cast<double>(kAngleBins);
  const int c = nearest_int(kFixed * core::libm_cos(angle));
  const int s = nearest_int(kFixed * core::libm_sin(angle));
  std::vector<TestPair> out;
  for (const TestPair& p : pattern) {
    TestPair q{};
    for (size_t end = 0; end < 4; end += 2) {
      q[end] = nearest_int(static_cast<double>(c * p[end] - s * p[end + 1]) / kFixed);
      q[end + 1] = nearest_int(static_cast<double>(s * p[end] + c * p[end + 1]) / kFixed);
    }
    out.push_back(q);
  }
  return out;
}

double orientation(const Image& image, int row, int col) {
  double m10 = 0.0, m01 = 0.0;
  for (int y = -kPatchRadius; y <= kPatchRadius; ++y) {
    for (int x = -kPatchRadius; x <= kPatchRadius; ++x) {
      if (x * x + y * y > kPatchRadius * kPatchRadius) continue;
      const double value = image.at(row + y, col + x);
      m10 += value * x;
      m01 += value * y;
    }
  }
  return std::atan2(m01, m10);
}

int angle_bin(double angle) {
  const int turn = nearest_int(angle * static_cast<double>(kAngleBins) / (2.0 * kPi));
  return (turn + kAngleBins) % kAngleBins;
}

Descriptor describe(const Image& smooth, int row, int col, int turn) {
  const std::vector<TestPair>& pattern = patterns()[static_cast<size_t>(turn)];
  Descriptor out{};
  for (size_t k = 0; k < kDescriptorBits; ++k) {
    const auto& [x1, y1, x2, y2] = pattern[k];
    if (smooth.at(row + y1, col + x1) < smooth.at(row + y2, col + x2)) out[k >> 5] |= 1U << (k & 31);
  }
  return out;
}

std::vector<int> features_per_level(const OrbOptions& options) {
  std::vector<double> areas{1.0};
  for (int level = 1; level < options.levels; ++level) {
    areas.push_back(areas.back() / (options.scale * options.scale));
  }
  double total = 0.0;
  for (double a : areas) total += a;
  std::vector<int> out;
  for (double a : areas) out.push_back(nearest_int(static_cast<double>(options.count) * a / total));
  return out;
}

std::vector<OrbFeature> extract(const Image& image, const OrbOptions& options) {
  std::vector<OrbFeature> found;
  const std::vector<int> quota = features_per_level(options);
  const std::vector<Image> levels = core::pyramid(image, options.levels, options.scale);
  for (size_t level = 0; level < levels.size(); ++level) {
    const Image& picture = levels[level];
    const Image harris = harris_response(structure_tensor(picture, kTensorSigma));
    const Image smooth = smoothed(picture, core::gaussian_window(kSmoothing));
    const double to_u = static_cast<double>(image.cols) / static_cast<double>(picture.cols);
    const double to_v = static_cast<double>(image.rows) / static_cast<double>(picture.rows);
    const std::vector<RowCol> corners =
        local_maxima(fast_response(picture), options.threshold, kMargin);
    for (const RowCol& at : strongest(corners, harris, quota[level])) {
      OrbFeature f;
      f.u = (static_cast<double>(at.col) + 0.5) * to_u;
      f.v = (static_cast<double>(at.row) + 0.5) * to_v;
      f.level = static_cast<int>(level);
      f.angle = orientation(picture, at.row, at.col);
      f.response = harris.at(at.row, at.col);
      f.descriptor = describe(smooth, at.row, at.col, options.oriented ? angle_bin(f.angle) : 0);
      found.push_back(f);
    }
  }
  return found;
}

}  // namespace slam::visual_geometry
