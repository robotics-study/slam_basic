#pragma once

// Oriented FAST corners with a rotated BRIEF descriptor (Rublee et al., ORB, ICCV 2011). C++
// mirror of python/slam/visual_geometry/orb.py, same operation order.
//
// Corners are detected on every level of an image pyramid. The direction from a corner to
// the intensity centroid of its patch gives an orientation. The descriptor holds 256
// comparisons between two pixels of the smoothed patch (Calonder et al., BRIEF, ECCV 2010),
// whose positions are rotated by the orientation. Two simplifications: the pairs are drawn
// from a Gaussian as in BRIEF and not selected by learning, and rotations are rounded to 12
// degrees.

#include <array>
#include <vector>

#include "slam/core/image.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_geometry {

inline constexpr int kPatchRadius = 15;  // in pixels of its level
inline constexpr int kAngleBins = 30;    // rotations of the pattern, 12 degrees apart

// (x, y) of the first and of the second pixel.
using TestPair = std::array<int, 4>;

struct OrbOptions {
  int count = 300;  // at most this many features per image
  int levels = 4;
  double scale = 1.2;       // between two levels
  double threshold = 15.0;  // of the segment test, in gray values
  bool oriented = true;     // false leaves the pattern unrotated, as in BRIEF
};

struct OrbFeature {
  double u = 0.0;  // image coordinates on level 0
  double v = 0.0;
  int level = 0;
  double angle = 0.0;     // radians, from +u toward +v
  double response = 0.0;  // Harris response on its level
  core::Descriptor descriptor{};
};

// 256 pairs of offsets, each coordinate Gaussian and rounded, inside the patch.
std::vector<TestPair> brief_pattern();
// The pattern rotated by turn * 12 degrees. Cosine and sine are rounded to integers first,
// so that no language rounds an offset differently.
std::vector<TestPair> rotated_pattern(const std::vector<TestPair>& pattern, int turn);

// Angle of the vector from the pixel to the intensity centroid of the disc around it, in
// (-pi, pi].
double orientation(const core::Image& image, int row, int col);
// The nearest of the 30 rotations.
int angle_bin(double angle);
// Bit k is 1 when the first pixel of pair k is darker than the second.
core::Descriptor describe(const core::Image& smooth, int row, int col, int turn);

// The total divided among the levels in proportion to their areas.
std::vector<int> features_per_level(const OrbOptions& options);
// Features of all levels, each level in the order of descending Harris response.
std::vector<OrbFeature> extract(const core::Image& image, const OrbOptions& options);

}  // namespace slam::visual_geometry
