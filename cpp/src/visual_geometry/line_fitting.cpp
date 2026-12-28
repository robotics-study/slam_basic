#include "slam/visual_geometry/line_fitting.hpp"

#include <cmath>

#include "slam/core/linalg.hpp"

namespace slam::visual_geometry {

using core::Point;

double distance(const Line& line, const Point& p) {
  return std::abs(line[0] * p.x + line[1] * p.y - line[2]);
}

std::optional<Line> line_through(const Point& p, const Point& q) {
  const double dx = q.x - p.x, dy = q.y - p.y;
  const double length = std::sqrt(dx * dx + dy * dy);
  if (length == 0.0) return std::nullopt;
  const double nx = -dy / length, ny = dx / length;
  return Line{nx, ny, nx * p.x + ny * p.y};
}

Line fit_line(const std::vector<Point>& points) {
  const double n = static_cast<double>(points.size());
  double mx = 0.0, my = 0.0;
  for (const Point& p : points) {
    mx += p.x;
    my += p.y;
  }
  mx /= n;
  my /= n;
  double xx = 0.0, xy = 0.0, yy = 0.0;
  for (const Point& p : points) {
    const double dx = p.x - mx, dy = p.y - my;
    xx += dx * dx;
    xy += dx * dy;
    yy += dy * dy;
  }
  const core::Matrix v = core::svd({{xx, xy}, {xy, yy}}).v;
  const double nx = v[0][1], ny = v[1][1];
  return {nx, ny, nx * mx + ny * my};
}

std::optional<std::pair<Line, core::RansacResult<Line>>> ransac_line(
    const std::vector<Point>& points, double threshold, core::Rng& rng, double confidence,
    int max_trials) {
  auto fit = [&](const std::vector<int>& sample) {
    const auto line = line_through(points[sample[0]], points[sample[1]]);
    return line ? std::vector<Line>{*line} : std::vector<Line>{};
  };
  auto error = [&](const Line& line, int i) { return distance(line, points[i]); };
  auto found = core::ransac<Line>(static_cast<int>(points.size()), 2, fit, error, threshold, rng,
                                  confidence, max_trials);
  if (!found) return std::nullopt;
  std::vector<Point> support;
  for (int i : found->inliers) support.push_back(points[i]);
  return std::make_pair(fit_line(support), *std::move(found));
}

std::vector<Point> wall_scan(const Point& start, const Point& end, int count, int outliers,
                             double sigma, const Point& low, const Point& high, core::Rng& rng) {
  std::vector<Point> points;
  for (int k = 0; k < outliers; ++k) {
    const double x = low.x + (high.x - low.x) * rng.uniform01();
    points.push_back({x, low.y + (high.y - low.y) * rng.uniform01()});
  }
  const double dx = end.x - start.x, dy = end.y - start.y;
  const double length = std::sqrt(dx * dx + dy * dy);
  for (int k = 0; k < count - outliers; ++k) {
    const double s = rng.uniform01();
    const double e = rng.gaussian(0.0, sigma);
    points.push_back({start.x + s * dx - e * dy / length, start.y + s * dy + e * dx / length});
  }
  return points;
}

}  // namespace slam::visual_geometry
