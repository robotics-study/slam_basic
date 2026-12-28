#pragma once

// Matching two rendered images and checking every match against the known geometry. C++
// mirror of python/slam/visual_geometry/feature_matching.py, same operation order.
//
// The scene is a corner of a room with posters, a box and, on request, a wall with a
// repeated texture. The renderer knows where the second camera sees every surface point, so
// a match is correct when it lies within a few pixels of that point (Mikolajczyk & Schmid,
// PAMI 27(10), 2005, use the same two measures, precision and recall).

#include <vector>

#include "slam/core/matching.hpp"
#include "slam/core/render.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"
#include "slam/visual_geometry/orb.hpp"

namespace slam::visual_geometry {

// Largest distance, in pixels, of a correct match from the true position.
inline constexpr double kMatchTolerance = 3.0;

// Two walls, a floor and a box, in camera-like axes: x right, y down, z away. With
// `repeated` the walls carry one small tile over and over.
std::vector<core::Facet> room_corner(core::Rng& rng, bool repeated);

struct Judged {
  std::vector<bool> correct;  // for every match
  int possible = 0;  // features of the first image that have a counterpart in the second
  int visible = 0;   // features of the first image whose surface point the second one sees
};

// Precision is sum(correct) / len(matches), recall is sum(correct) / possible, and the
// repeatability of the detector is possible / visible.
Judged judge(const std::vector<core::Facet>& scene, const core::CameraConfig& camera,
             const core::Pose3& first, const core::Pose3& second, const std::vector<OrbFeature>& a,
             const std::vector<OrbFeature>& b, const std::vector<core::Match>& matches);

}  // namespace slam::visual_geometry
