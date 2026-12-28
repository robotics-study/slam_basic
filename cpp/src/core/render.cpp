#include "slam/core/render.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "slam/core/se3.hpp"

namespace slam::core {

namespace {

// Offsets of the four rays inside a pixel, along each axis.
constexpr double kSubpixel[] = {0.25, 0.75};
// A point counts as visible when nothing lies closer to the camera by this fraction.
constexpr double kOcclusion = 1e-6;
constexpr double kMiss = std::numeric_limits<double>::infinity();

Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

struct Hit {
  double t = kMiss;
  double a = 0.0;
  double b = 0.0;
};

// Depth t and position (a, b) on the facet of the ray eye + t d; t = inf for a miss.
Hit hit(const Facet& facet, const Vec3& eye, const Vec3& d) {
  const Vec3 n = cross(facet.right, facet.down);
  const Vec3 o{facet.corner[0] - eye[0], facet.corner[1] - eye[1], facet.corner[2] - eye[2]};
  const double t =
      (n[0] * o[0] + n[1] * o[1] + n[2] * o[2]) / (n[0] * d[0] + n[1] * d[1] + n[2] * d[2]);
  // A ray parallel to the facet divides by zero; NaN and infinity fail the comparisons.
  const double x = t * d[0] - o[0], y = t * d[1] - o[1], z = t * d[2] - o[2];
  const double a = x * facet.right[0] + y * facet.right[1] + z * facet.right[2];
  const double b = x * facet.down[0] + y * facet.down[1] + z * facet.down[2];
  const bool inside = t > 0.0 && a >= 0.0 && a < facet.width && b >= 0.0 && b < facet.height;
  return {inside ? t : kMiss, a, b};
}

double first_depth(const std::vector<Facet>& scene, const Vec3& eye, const Vec3& d) {
  double depth = kMiss;
  for (const Facet& facet : scene) depth = std::min(depth, hit(facet, eye, d).t);
  return depth;
}

}  // namespace

Image mosaic(int width, int height, int shapes, Rng& rng) {
  Image out(height, width, kBackground);
  const int largest = std::max(4, std::min(width, height) / 3);
  for (int k = 0; k < shapes; ++k) {
    const int col = rng.below(width);
    const int row = rng.below(height);
    const int half_w = 2 + rng.below(largest - 2);
    const int half_h = 2 + rng.below(largest - 2);
    const int coarse = rng.below(16);
    const double value = static_cast<double>(16 * coarse + rng.below(16));
    const bool round = rng.below(3) == 0;
    for (int r = std::max(0, row - half_h); r <= std::min(height - 1, row + half_h); ++r) {
      for (int c = std::max(0, col - half_w); c <= std::min(width - 1, col + half_w); ++c) {
        const int x = c - col, y = r - row;
        const bool outside = round && x * x * half_h * half_h + y * y * half_w * half_w >
                                          half_w * half_h * half_w * half_h;
        if (!outside) out.at(r, c) = value;
      }
    }
  }
  return out;
}

Image tiled(const Image& tile, int across, int down) {
  Image out(tile.rows * down, tile.cols * across);
  for (int r = 0; r < out.rows; ++r) {
    for (int c = 0; c < out.cols; ++c) out.at(r, c) = tile.at(r % tile.rows, c % tile.cols);
  }
  return out;
}

Image render(const std::vector<Facet>& scene, const CameraConfig& camera, const Pose3& pose,
             const Light& light, Rng& rng) {
  Image out(camera.height, camera.width);
  const Rotation& r = pose.r;
  for (int row = 0; row < camera.height; ++row) {
    for (int col = 0; col < camera.width; ++col) {
      double total = 0.0;
      for (double dv : kSubpixel) {
        for (double du : kSubpixel) {
          const double x = (col + du - camera.cx) / camera.fx;
          const double y = (row + dv - camera.cy) / camera.fy;
          // The camera z of this direction is 1, so the ray parameter is the depth.
          const Vec3 d{r[0] * x + r[1] * y + r[2], r[3] * x + r[4] * y + r[5],
                       r[6] * x + r[7] * y + r[8]};
          Hit nearest;
          const Facet* shown = nullptr;
          for (const Facet& facet : scene) {
            const Hit found = hit(facet, pose.t, d);
            if (found.t < nearest.t) {
              nearest = found;
              shown = &facet;
            }
          }
          if (shown == nullptr) {
            total += kBackground;
            continue;
          }
          const Image& texture = shown->texture;
          total += bilinear(texture, nearest.a * (static_cast<double>(texture.cols) / shown->width),
                            nearest.b * (static_cast<double>(texture.rows) / shown->height));
        }
      }
      double value = light.gain * (total / 4.0) + light.offset;
      if (light.sigma > 0.0) {
        const uint64_t z = rng.next_u64();
        const uint64_t parts =
            (z & 0xFFFF) + ((z >> 16) & 0xFFFF) + ((z >> 32) & 0xFFFF) + (z >> 48);
        const double unit = (static_cast<double>(parts) - 131070.0) / 65536.0 * std::sqrt(3.0);
        value = value + light.sigma * unit;
      }
      out.at(row, col) = to_byte(value);
    }
  }
  return out;
}

std::optional<Vec3> surface_point(const std::vector<Facet>& scene, const CameraConfig& camera,
                                  const Pose3& pose, const Pixel& pixel) {
  const Vec3 d = rotate(pose.r, back_project(camera, pixel));
  const double depth = first_depth(scene, pose.t, d);
  if (depth == kMiss) return std::nullopt;
  return Vec3{pose.t[0] + depth * d[0], pose.t[1] + depth * d[1], pose.t[2] + depth * d[2]};
}

std::optional<Pixel> corresponding_pixel(const std::vector<Facet>& scene,
                                         const CameraConfig& camera, const Pose3& first,
                                         const Pose3& second, const Pixel& pixel) {
  const std::optional<Vec3> point = surface_point(scene, camera, first, pixel);
  if (!point) return std::nullopt;
  const Vec3 p = act_inverse(second, *point);
  if (p[2] <= 0.0) return std::nullopt;
  const Pixel seen = project(camera, p);
  if (!(0.0 <= seen.u && seen.u < camera.width && 0.0 <= seen.v && seen.v < camera.height)) {
    return std::nullopt;
  }
  const Vec3 direction{(*point)[0] - second.t[0], (*point)[1] - second.t[1],
                       (*point)[2] - second.t[2]};
  // The ray parameter of the point itself is 1.
  if (first_depth(scene, second.t, direction) < 1.0 - kOcclusion) return std::nullopt;
  return seen;
}

}  // namespace slam::core
