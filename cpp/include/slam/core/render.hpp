#pragma once

// Grayscale images of textured rectangles, seen through the pinhole model (spec/
// data_formats.md, "렌더링한 영상"). C++ mirror of python/slam/core/render.py, same operation
// order.
//
// A scene is a list of facets, flat rectangles that carry a texture. Rendering casts four
// rays per pixel and averages the texture values where they hit. The geometry is known, so
// the pixel at which a second camera sees the same surface point is known too. Textures come
// from core/rng. No sine, logarithm or exponential is evaluated per pixel, so the bytes are
// the same in every language.

#include <optional>
#include <vector>

#include "slam/core/camera.hpp"
#include "slam/core/image.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

inline constexpr double kBackground = 128.0;

// The rectangle corner + a right + b down with 0 <= a < width and 0 <= b < height, in
// meters. `right` and `down` are orthogonal unit vectors. The texture covers it.
struct Facet {
  Vec3 corner{};
  Vec3 right{};
  Vec3 down{};
  double width = 0.0;
  double height = 0.0;
  Image texture;
};

// What the sensor adds to the texture value x: gain * x + offset + noise.
struct Light {
  double gain = 1.0;
  double offset = 0.0;
  double sigma = 0.0;
};

// Gray rectangles and ellipses on top of each other. Seven draws per shape: center, size,
// value and kind.
Image mosaic(int width, int height, int shapes, Rng& rng);
// The same tile again and again: a texture on which places cannot be told apart.
Image tiled(const Image& tile, int across, int down);

// The image from T_world_camera = pose, as bytes. One draw per pixel, row by row, when
// light.sigma > 0. The noise is a sum of four uniform numbers with variance sigma^2.
Image render(const std::vector<Facet>& scene, const CameraConfig& camera, const Pose3& pose,
             const Light& light, Rng& rng);

// World coordinates of the surface that the pixel shows; nullopt for the background.
std::optional<Vec3> surface_point(const std::vector<Facet>& scene, const CameraConfig& camera,
                                  const Pose3& pose, const Pixel& pixel);
// Where the second camera sees the surface point behind a pixel of the first. nullopt for the
// background, and for a point that is hidden or outside the second image.
std::optional<Pixel> corresponding_pixel(const std::vector<Facet>& scene,
                                         const CameraConfig& camera, const Pose3& first,
                                         const Pose3& second, const Pixel& pixel);

}  // namespace slam::core
