#include "slam/core/points.hpp"

#include <bit>
#include <stdexcept>

namespace slam::core {
namespace {

// Start (x, y) and direction (dx, dy) of a wall face.
struct Face {
  double x, y, dx, dy;
};

// Faces between an occupied and a free cell, moved kWallOffset into the free side.
// Row-major over the occupied cells, neighbours up, down, left, right.
std::vector<Face> wall_faces(const ScanGrid& grid) {
  double res = grid.resolution();
  double reach = 0.5 * res + kWallOffset;
  std::vector<Face> faces;
  auto free = [&](int row, int col) { return grid.in_bounds(row, col) && !grid.occupied(row, col); };
  for (int r = 0; r < grid.height(); ++r) {
    for (int c = 0; c < grid.width(); ++c) {
      if (!grid.occupied(r, c)) continue;
      Point p = grid.cell_to_world(r, c);
      double left = p.x - 0.5 * res, low = p.y - 0.5 * res;
      if (free(r - 1, c)) faces.push_back({left, p.y + reach, res, 0.0});
      if (free(r + 1, c)) faces.push_back({left, p.y - reach, res, 0.0});
      if (free(r, c - 1)) faces.push_back({p.x - reach, low, 0.0, res});
      if (free(r, c + 1)) faces.push_back({p.x + reach, low, 0.0, res});
    }
  }
  return faces;
}

double between(Rng& rng, double low, double high) { return low + (high - low) * rng.uniform01(); }

}  // namespace

std::vector<Vec3> place_points(const PointsConfig& config, const ScanGrid& grid, long long seed) {
  Rng rng = substream(seed, Stream::WORLD);
  std::vector<Vec3> points = config.listed;
  if (config.walls.has_value()) {
    std::vector<Face> faces = wall_faces(grid);
    if (faces.empty()) {
      throw std::runtime_error("points.walls needs a map with a wall next to free space");
    }
    for (int k = 0; k < config.walls->count; ++k) {
      const Face& f = faces[static_cast<size_t>(rng.below(static_cast<int>(faces.size())))];
      double s = rng.uniform01();
      double z = between(rng, config.walls->z_min, config.walls->z_max);
      points.push_back({f.x + s * f.dx, f.y + s * f.dy, z});
    }
  }
  if (config.box.has_value()) {
    const Vec3 &low = config.box->low, &high = config.box->high;
    for (int k = 0; k < config.box->count; ++k) {
      Vec3 p;
      for (size_t axis = 0; axis < 3; ++axis) p[axis] = between(rng, low[axis], high[axis]);
      points.push_back(p);
    }
  }
  return points;
}

Descriptor draw_descriptor(Rng& rng) {
  Descriptor d;
  for (std::uint32_t& word : d) word = static_cast<std::uint32_t>(rng.next_u64() >> 32);
  return d;
}

std::vector<Descriptor> place_descriptors(size_t n_points, long long seed) {
  Rng rng = substream(seed, Stream::DESCRIPTOR);
  std::vector<Descriptor> out;
  for (size_t k = 0; k < n_points; ++k) out.push_back(draw_descriptor(rng));
  return out;
}

int hamming(const Descriptor& a, const Descriptor& b) {
  int distance = 0;
  for (size_t k = 0; k < a.size(); ++k) distance += std::popcount(a[k] ^ b[k]);
  return distance;
}

}  // namespace slam::core
