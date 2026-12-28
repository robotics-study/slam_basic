#include "slam/visual_geometry/dlt.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/linalg.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_geometry {

using core::Point;
using core::Vec3;

Similarity normalizing_transform(const std::vector<Point>& points) {
  const double n = static_cast<double>(points.size());
  double mx = 0.0, my = 0.0;
  for (const Point& p : points) {
    mx += p.x;
    my += p.y;
  }
  mx /= n;
  my /= n;
  double spread = 0.0;
  for (const Point& p : points) {
    spread += std::sqrt((p.x - mx) * (p.x - mx) + (p.y - my) * (p.y - my));
  }
  // Coincident points have no spread; any scale is as good as another.
  return {spread == 0.0 ? 1.0 : std::sqrt(2.0) * n / spread, mx, my};
}

std::vector<Point> normalized(const std::vector<Point>& points, const Similarity& t) {
  std::vector<Point> out;
  out.reserve(points.size());
  for (const Point& p : points) out.push_back({t.s * (p.x - t.mx), t.s * (p.y - t.my)});
  return out;
}

Mat3 similarity_matrix(const Similarity& t) {
  return {t.s, 0.0, -t.s * t.mx, 0.0, t.s, -t.s * t.my, 0.0, 0.0, 1.0};
}

Mat3 unit_norm(const Mat3& m) {
  double total = 0.0;
  for (double x : m) total += x * x;
  const double n = std::sqrt(total);
  Mat3 out;
  for (size_t k = 0; k < 9; ++k) out[k] = m[k] / n;
  return out;
}

Point transfer(const Mat3& h, const Point& p) {
  const Vec3 v = core::rotate(h, {p.x, p.y, 1.0});
  return {v[0] / v[2], v[1] / v[2]};
}

Mat3 homography(const std::vector<Point>& source, const std::vector<Point>& target) {
  const Similarity ts = normalizing_transform(source), tt = normalizing_transform(target);
  const std::vector<Point> from = normalized(source, ts), to = normalized(target, tt);
  core::Matrix rows;
  for (size_t i = 0; i < from.size(); ++i) {
    const auto [x, y] = from[i];
    const auto [u, v] = to[i];
    rows.push_back({x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y, -u});
    rows.push_back({0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y, -v});
  }
  const core::Vector h = core::null_vector(rows);
  Mat3 core_map;
  std::copy(h.begin(), h.end(), core_map.begin());
  const Mat3 undo{1.0 / tt.s, 0.0, tt.mx, 0.0, 1.0 / tt.s, tt.my, 0.0, 0.0, 1.0};
  Mat3 full = unit_norm(core::multiply(core::multiply(undo, core_map), similarity_matrix(ts)));
  const double depth = full[6] * source[0].x + full[7] * source[0].y + full[8];
  if (!(depth >= 0.0)) {
    for (double& x : full) x = -x;
  }
  return full;
}

}  // namespace slam::visual_geometry
