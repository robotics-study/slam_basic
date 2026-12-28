#include "slam/visual_geometry/feature_matching.hpp"

#include <algorithm>
#include <optional>

namespace slam::visual_geometry {

using core::Facet;
using core::Image;
using core::Vec3;

std::vector<Facet> room_corner(core::Rng& rng, bool repeated) {
  auto wall = [&](int across, int down) {
    if (repeated) return core::tiled(core::mosaic(32, 32, 8, rng), across, down);
    return core::mosaic(32 * across, 32 * down, 20 * across * down, rng);
  };
  const Image back = wall(8, 5);
  const Image side = wall(8, 5);
  const Image floor = core::mosaic(128, 128, 40, rng);
  const Image front = core::mosaic(96, 96, 60, rng);
  const Image flank = core::mosaic(96, 96, 60, rng);
  const Vec3 x{1.0, 0.0, 0.0}, y{0.0, 1.0, 0.0}, z{0.0, 0.0, 1.0}, away{0.0, 0.0, -1.0};
  return {
      {{-2.0, -1.5, 4.0}, x, y, 4.0, 2.5, back},  {{2.0, -1.5, 4.0}, away, y, 4.0, 2.5, side},
      {{-2.0, 1.0, 4.0}, x, away, 4.0, 4.0, floor}, {{-1.1, 0.1, 2.6}, x, y, 0.9, 0.9, front},
      {{-0.2, 0.1, 2.6}, z, y, 0.9, 0.9, flank},
  };
}

Judged judge(const std::vector<Facet>& scene, const core::CameraConfig& camera,
             const core::Pose3& first, const core::Pose3& second, const std::vector<OrbFeature>& a,
             const std::vector<OrbFeature>& b, const std::vector<core::Match>& matches) {
  auto close = [](const core::Pixel& at, const OrbFeature& g) {
    const double du = g.u - at.u, dv = g.v - at.v;
    return du * du + dv * dv <= kMatchTolerance * kMatchTolerance;
  };
  std::vector<std::optional<core::Pixel>> truth;
  for (const OrbFeature& f : a) {
    truth.push_back(core::corresponding_pixel(scene, camera, first, second, {f.u, f.v}));
  }
  Judged out;
  for (const core::Match& m : matches) {
    const auto& at = truth[static_cast<size_t>(m.query)];
    out.correct.push_back(at && close(*at, b[static_cast<size_t>(m.train)]));
  }
  for (const auto& at : truth) {
    if (!at) continue;
    ++out.visible;
    if (std::any_of(b.begin(), b.end(), [&](const OrbFeature& g) { return close(*at, g); })) {
      ++out.possible;
    }
  }
  return out;
}

}  // namespace slam::visual_geometry
