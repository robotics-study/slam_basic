#include "slam/visual_geometry/perspective_n_point.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "slam/core/factors.hpp"
#include "slam/core/linalg.hpp"
#include "slam/core/reprojection.hpp"
#include "slam/core/se3.hpp"
#include "slam/core/similarity.hpp"

namespace slam::visual_geometry {

using core::CameraConfig;
using core::Evaluation;
using core::Matrix;
using core::Pixel;
using core::Point;
using core::Pose3;
using core::Rotation;
using core::Vec3;
using core::Vector;

namespace {

constexpr int kMaxReestimations = 5;
// Relative size below which a polynomial value is rounding noise. A double root touches
// zero without a change of sign and is only found this way.
constexpr double kRootNoise = 1e-12;
// Denominator of u below which numerator and denominator vanish together.
constexpr double kSingular = 1e-6;
// Relative error of the law of cosines above which a candidate is no solution.
constexpr double kConsistent = 1e-9;
// Relative difference of the distances below which two solutions are the same.
constexpr double kSame = 1e-6;
// Extent of the points across their best plane, relative to their extent along it, below
// which three control points replace four.
constexpr double kFlat = 1e-4;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

// The polynomial at x and the scale of its rounding error.
std::pair<double, double> value_at(const Vector& c, double x) {
  double value = 0.0, size = 0.0;
  for (const double a : c) {
    value = value * x + a;
    size = size * std::abs(x) + std::abs(a);
  }
  return {value, kRootNoise * size};
}

double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

Vec3 minus(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

Vec3 unit(const Vec3& a) {
  const double n = std::sqrt(dot(a, a));
  return {a[0] / n, a[1] / n, a[2] / n};
}

std::vector<Vec3> bearings(const std::vector<Point>& rays) {
  std::vector<Vec3> out;
  for (const Point& p : rays) out.push_back(unit({p.x, p.y, 1.0}));
  return out;
}

// Squared sides of the triangle at these distances minus the given ones.
Vec3 law_of_cosines(const Triangle& tri, const Vec3& s) {
  const auto& [a, b, c] = tri.sides;
  const auto& [ca, cb, cg] = tri.cosines;
  return {s[1] * s[1] + s[2] * s[2] - 2.0 * s[1] * s[2] * ca - a,
          s[0] * s[0] + s[2] * s[2] - 2.0 * s[0] * s[2] * cb - b,
          s[0] * s[0] + s[1] * s[1] - 2.0 * s[0] * s[1] * cg - c};
}

// Newton steps on the three equations. They remove the digits that the quartic loses where
// numerator and denominator of u are both small.
Vec3 polish(const Triangle& tri, Vec3 s) {
  const auto& [ca, cb, cg] = tri.cosines;
  for (int k = 0; k < 3; ++k) {
    const auto [f1, f2, f3] = law_of_cosines(tri, s);
    const double a = 2.0 * (s[1] - s[2] * ca), b = 2.0 * (s[2] - s[1] * ca);
    const double c = 2.0 * (s[0] - s[2] * cb), e = 2.0 * (s[2] - s[0] * cb);
    const double g = 2.0 * (s[0] - s[1] * cg), h = 2.0 * (s[1] - s[0] * cg);
    const double det = a * e * g + b * c * h;
    if (det == 0.0) break;
    s = {s[0] - (b * h * f2 + a * e * f3 - e * h * f1) / det,
         s[1] - (e * g * f1 + b * c * f3 - b * g * f2) / det,
         s[2] - (c * h * f1 + a * g * f2 - a * c * f3) / det};
  }
  return s;
}

// Right-handed axes attached to a triangle, as columns: along the first side, in the plane,
// and along the normal.
Rotation axes_of(const std::vector<Vec3>& p) {
  const Vec3 x = unit(minus(p[1], p[0]));
  const Vec3 z = unit(cross(x, minus(p[2], p[0])));
  const Vec3 y = cross(z, x);
  return {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]};
}

Vec3 difference(const Vector& v, size_t a, size_t b) {
  return {v[3 * a] - v[3 * b], v[3 * a + 1] - v[3 * b + 1], v[3 * a + 2] - v[3 * b + 2]};
}

// Coefficients of the null vectors that give the controls their known mutual distances:
// linear in the products of coefficients, then Gauss-Newton.
std::optional<Vector> betas(const ControlPoints& control, const Matrix& basis, size_t size) {
  const size_t count = control.points.size();
  std::vector<std::vector<Vec3>> d;
  Vector squared;
  for (size_t a = 0; a < count; ++a) {
    for (size_t b = a + 1; b < count; ++b) {
      std::vector<Vec3> row;
      for (size_t k = 0; k < size; ++k) row.push_back(difference(basis[k], a, b));
      d.push_back(row);
      const Vec3 side = minus(control.points[a], control.points[b]);
      squared.push_back(dot(side, side));
    }
  }
  const size_t products = size * (size + 1) / 2;
  if (products > d.size()) return std::nullopt;
  Matrix rows;
  for (const auto& e : d) {
    Vector row;
    for (size_t i = 0; i < size; ++i) {
      for (size_t j = i; j < size; ++j) row.push_back((i == j ? 1.0 : 2.0) * dot(e[i], e[j]));
    }
    rows.push_back(row);
  }
  const auto [upper, rhs] = core::householder_qr(rows, squared);
  for (size_t k = 0; k < products; ++k) {
    if (upper[k][k] == 0.0) return std::nullopt;
  }
  const Vector solution = core::solve_upper(upper, rhs);
  const double lead = std::sqrt(std::abs(solution[0]));
  if (lead == 0.0) return std::nullopt;

  auto evaluate = [&](const std::vector<Vector>& values) -> Evaluation {
    Vector e;
    Matrix jacobian;
    for (size_t p = 0; p < d.size(); ++p) {
      Vec3 x{0.0, 0.0, 0.0};
      for (size_t k = 0; k < size; ++k) {
        for (size_t i = 0; i < 3; ++i) x[i] += values[0][k] * d[p][k][i];
      }
      e.push_back(squared[p] - (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]));
      Vector row;
      for (size_t k = 0; k < size; ++k) row.push_back(-2.0 * dot(x, d[p][k]));
      jacobian.push_back(row);
    }
    return {e, {jacobian}};
  };
  Matrix identity = core::zeros(static_cast<int>(d.size()), static_cast<int>(d.size()));
  for (size_t k = 0; k < d.size(); ++k) identity[k][k] = 1.0;
  core::Variable start;
  start.value = {lead};
  for (size_t k = 1; k < size; ++k) start.value.push_back(solution[k] / lead);
  start.dim = static_cast<int>(size);
  return core::optimize({start}, {core::Residual{{0}, identity, evaluate}}).state[0];
}

}  // namespace

Vector real_roots(Vector c) {
  while (!c.empty() && c[0] == 0.0) c.erase(c.begin());
  if (c.size() < 2) return {};
  const size_t degree = c.size() - 1;
  if (degree == 1) return {-c[1] / c[0]};
  double bound = 0.0;
  for (size_t k = 1; k < c.size(); ++k) bound = std::max(bound, std::abs(c[k] / c[0]));
  bound += 1.0;
  Vector derivative;
  for (size_t k = 0; k < degree; ++k) derivative.push_back(c[k] * static_cast<double>(degree - k));
  Vector nodes{-bound};
  for (const double x : real_roots(derivative)) nodes.push_back(x);
  nodes.push_back(bound);
  Vector values;
  for (const double x : nodes) {
    const auto [value, noise] = value_at(c, x);
    values.push_back(std::abs(value) <= noise ? 0.0 : value);
  }
  Vector roots;
  for (size_t k = 0; k < nodes.size(); ++k) {
    if (values[k] == 0.0) roots.push_back(nodes[k]);
    if (k + 1 == nodes.size() || !(values[k] * values[k + 1] < 0.0)) continue;
    double low = nodes[k], high = nodes[k + 1];
    while (true) {
      const double middle = 0.5 * (low + high);
      if (!(low < middle && middle < high)) break;
      if ((value_at(c, middle).first < 0.0) == (values[k] < 0.0)) {
        low = middle;
      } else {
        high = middle;
      }
    }
    roots.push_back(low);
  }
  return roots;
}

Triangle triangle(const std::vector<Vec3>& points, const std::vector<Point>& rays) {
  const std::vector<Vec3> j = bearings(rays);
  const Vec3 a = minus(points[1], points[2]), b = minus(points[0], points[2]),
             c = minus(points[0], points[1]);
  return {{dot(a, a), dot(b, b), dot(c, c)}, {dot(j[1], j[2]), dot(j[0], j[2]), dot(j[0], j[1])}};
}

Vector quartic(const Triangle& tri) {
  const auto& [a, b, c] = tri.sides;
  const auto& [ca, cb, cg] = tri.cosines;
  const double q = (a - c) / b, r = c / b;
  const double n0 = q - 1.0, n1 = -2.0 * q * cb, n2 = 1.0 + q;
  const double d0 = -2.0 * ca, d1 = 2.0 * cg;
  const double e0 = d0 * d0, e1 = 2.0 * d0 * d1, e2 = d1 * d1;
  const double s = -2.0 * cb;
  return {n0 * n0 - r * e0,
          2.0 * n0 * n1 - 2.0 * cg * (n0 * d0) - r * (e1 + s * e0),
          e0 + (n1 * n1 + 2.0 * n0 * n2) - 2.0 * cg * (n0 * d1 + n1 * d0) -
              r * (e2 + s * e1 + e0),
          e1 + 2.0 * n1 * n2 - 2.0 * cg * (n1 * d1 + n2 * d0) - r * (s * e2 + e1),
          e2 + n2 * n2 - 2.0 * cg * (n2 * d1) - r * e2};
}

std::vector<Vec3> distances(const Triangle& tri) {
  const auto& [a, b, c] = tri.sides;
  const auto& [ca, cb, cg] = tri.cosines;
  const double q = (a - c) / b, r = c / b;
  std::vector<Vec3> found;
  for (const double v : real_roots(quartic(tri))) {
    if (!(v > 0.0)) continue;
    const double span = 1.0 + v * v - 2.0 * v * cb;
    const double numerator = (q - 1.0) * v * v - 2.0 * q * cb * v + 1.0 + q;
    const double denominator = 2.0 * (cg - v * ca);
    Vector ratios;
    if (std::abs(denominator) > kSingular) {
      ratios = {numerator / denominator};
    } else {
      const double half = std::sqrt(std::max(0.0, cg * cg - 1.0 + r * span));
      ratios = {cg - half, cg + half};
    }
    for (const double u : ratios) {
      const double s1 = std::sqrt(b / span);
      const Vec3 s = polish(tri, {s1, u * s1, v * s1});
      const Vec3 e = law_of_cosines(tri, s);
      const double error = std::max({std::abs(e[0]), std::abs(e[1]), std::abs(e[2])});
      if (!(std::min({s[0], s[1], s[2]}) > 0.0) || !(error <= kConsistent * (a + b + c))) continue;
      const bool known = std::any_of(found.begin(), found.end(), [&](const Vec3& o) {
        return std::max({std::abs(s[0] - o[0]), std::abs(s[1] - o[1]), std::abs(s[2] - o[2])}) <=
               kSame * s[0];
      });
      if (!known) found.push_back(s);
    }
  }
  return found;
}

std::vector<Pose3> p3p(const std::vector<Vec3>& points, const std::vector<Point>& rays) {
  const Vec3 normal = cross(minus(points[1], points[0]), minus(points[2], points[0]));
  const Triangle tri = triangle(points, rays);
  const double longest = std::max({tri.sides[0], tri.sides[1], tri.sides[2]});
  if (dot(normal, normal) <= kRootNoise * longest * longest) return {};
  const std::vector<Vec3> j = bearings(rays);
  const Rotation world = axes_of(points);
  std::vector<Pose3> poses;
  for (const Vec3& s : distances(tri)) {
    std::vector<Vec3> seen;
    for (size_t k = 0; k < 3; ++k) seen.push_back({s[k] * j[k][0], s[k] * j[k][1], s[k] * j[k][2]});
    const Rotation r = core::multiply(world, core::transpose(axes_of(seen)));
    poses.push_back({r, minus(points[0], core::rotate(r, seen[0]))});
  }
  return poses;
}

ControlPoints control_points(const std::vector<Vec3>& points) {
  const double n = static_cast<double>(points.size());
  Vec3 center{0.0, 0.0, 0.0};
  for (const Vec3& p : points) {
    for (size_t k = 0; k < 3; ++k) center[k] += p[k];
  }
  const Vec3 c{center[0] / n, center[1] / n, center[2] / n};
  Matrix offsets;
  for (const Vec3& p : points) {
    const Vec3 d = minus(p, c);
    offsets.push_back({d[0], d[1], d[2]});
  }
  const core::Svd f = core::svd(offsets);
  const size_t count = f.s[2] <= kFlat * f.s[0] ? 2 : 3;
  std::vector<Vec3> axes;
  Vector size;
  ControlPoints out;
  out.points.push_back(c);
  for (size_t k = 0; k < count; ++k) {
    const Vec3 a{f.v[0][k], f.v[1][k], f.v[2][k]};
    const double m = f.s[k] / std::sqrt(n);
    axes.push_back(a);
    size.push_back(m);
    out.points.push_back({c[0] + m * a[0], c[1] + m * a[1], c[2] + m * a[2]});
  }
  for (const Vector& d : offsets) {
    Vector w{1.0};
    for (size_t k = 0; k < count; ++k) {
      w.push_back(dot(axes[k], {d[0], d[1], d[2]}) / size[k]);
      w[0] -= w.back();
    }
    out.weights.push_back(w);
  }
  return out;
}

Matrix control_system(const ControlPoints& control, const std::vector<Point>& rays) {
  Matrix rows;
  for (size_t i = 0; i < rays.size(); ++i) {
    Vector first, second;
    for (const double a : control.weights[i]) {
      first.insert(first.end(), {a, 0.0, -rays[i].x * a});
      second.insert(second.end(), {0.0, a, -rays[i].y * a});
    }
    rows.push_back(first);
    rows.push_back(second);
  }
  return rows;
}

std::optional<Pose3> epnp(const std::vector<Vec3>& points, const std::vector<Point>& rays) {
  if (points.size() < kMinEpnp) throw std::invalid_argument("epnp: at least 5 points required");
  const ControlPoints control = control_points(points);
  const Matrix basis = core::null_space(control_system(control, rays), 3);
  std::optional<Pose3> best;
  double smallest = kInfinity;
  for (size_t size = 1; size <= 3; ++size) {
    const auto beta = betas(control, basis, size);
    if (!beta) continue;
    Vector x(basis[0].size(), 0.0);
    for (size_t b = 0; b < size; ++b) {
      for (size_t k = 0; k < x.size(); ++k) x[k] += (*beta)[b] * basis[b][k];
    }
    std::vector<Vec3> seen;
    double depth = 0.0;
    for (const Vector& w : control.weights) {
      Vec3 p{0.0, 0.0, 0.0};
      for (size_t j = 0; j < w.size(); ++j) {
        for (size_t k = 0; k < 3; ++k) p[k] += w[j] * x[3 * j + k];
      }
      seen.push_back(p);
      depth += p[2];
    }
    if (depth < 0.0) {  // a null vector has no sign, but the points are in front
      for (Vec3& p : seen) p = {-p[0], -p[1], -p[2]};
    }
    const Pose3 pose = core::rigid(core::align_points(seen, points, false));
    double error = 0.0;
    for (size_t i = 0; i < points.size(); ++i) {
      const Vec3 q = core::act_inverse(pose, points[i]);
      if (!(q[2] > 0.0)) {
        error = kInfinity;
        break;
      }
      const double dx = rays[i].x - q[0] / q[2], dy = rays[i].y - q[1] / q[2];
      error += dx * dx + dy * dy;
    }
    if (error < smallest) {
      best = pose;
      smallest = error;
    }
  }
  return best;
}

Pose3 refine_pose(const CameraConfig& camera, const std::vector<Vec3>& points,
                  const std::vector<Pixel>& pixels, const Pose3& start) {
  std::vector<core::Variable> variables{core::pose3_variable(start)};
  std::vector<core::Residual> residuals;
  for (size_t k = 0; k < points.size(); ++k) {
    variables.push_back(core::point3_variable(points[k], true));
    residuals.push_back(core::reprojection_residual(0, static_cast<int>(k) + 1, camera,
                                                    {pixels[k].u, pixels[k].v}));
  }
  core::Options options;
  options.step_tolerance = 1e-9;
  return core::to_pose3(core::optimize(variables, residuals, options).state[0]);
}

std::optional<Matrix> pose_covariance(const CameraConfig& camera, const std::vector<Vec3>& points,
                                      const Pose3& pose, double sigma) {
  Matrix information = core::zeros(6, 6);
  for (const Vec3& point : points) {
    for (const Vector& j : core::pose_jacobian(camera, core::act_inverse(pose, point))) {
      for (size_t r = 0; r < 6; ++r) {
        for (size_t c = 0; c < 6; ++c) information[r][c] += j[r] * j[c] / (sigma * sigma);
      }
    }
  }
  if (!core::cholesky(information)) return std::nullopt;
  return core::spd_inverse(information);
}

double pixel_error(const CameraConfig& camera, const Pose3& pose, const Vec3& point,
                   const Pixel& pixel) {
  const Vec3 p = core::act_inverse(pose, point);
  if (!(p[2] > 0.0)) return kInfinity;
  const Pixel seen = core::project(camera, p);
  const double du = pixel.u - seen.u, dv = pixel.v - seen.v;
  return std::sqrt(du * du + dv * dv);
}

std::optional<CameraPose> estimate_pose(const CameraConfig& camera,
                                        const std::vector<Vec3>& points,
                                        const std::vector<Pixel>& pixels, double threshold,
                                        core::Rng& rng, double confidence, int max_trials) {
  std::vector<Point> rays;
  for (const Pixel& z : pixels) {
    const Vec3 ray = core::back_project(camera, z);
    rays.push_back({ray[0], ray[1]});
  }
  auto fit = [&](const std::vector<int>& sample) {
    std::vector<Vec3> x;
    std::vector<Point> f;
    for (const int i : sample) {
      x.push_back(points[static_cast<size_t>(i)]);
      f.push_back(rays[static_cast<size_t>(i)]);
    }
    return p3p(x, f);
  };
  auto error = [&](const Pose3& pose, int i) {
    return pixel_error(camera, pose, points[static_cast<size_t>(i)],
                       pixels[static_cast<size_t>(i)]);
  };
  const int count = static_cast<int>(points.size());
  auto found = core::ransac<Pose3>(count, kPnpSampleSize, fit, error, threshold, rng, confidence,
                                   max_trials);
  // Every sample is fitted exactly by its own three points, which confirms nothing.
  if (!found || found->inliers.size() <= kPnpSampleSize) return std::nullopt;
  Pose3 refined = found->model;
  std::vector<int> inliers = found->inliers;
  for (int round = 0; round < kMaxReestimations; ++round) {
    std::vector<Vec3> x;
    std::vector<Pixel> z;
    for (const int i : inliers) {
      x.push_back(points[static_cast<size_t>(i)]);
      z.push_back(pixels[static_cast<size_t>(i)]);
    }
    refined = refine_pose(camera, x, z, refined);
    std::vector<int> again;
    for (int i = 0; i < count; ++i) {
      if (error(refined, i) <= threshold) again.push_back(i);
    }
    if (again == inliers || again.size() <= kPnpSampleSize) break;
    inliers = again;
  }
  return CameraPose{found->model, refined, inliers, found->trials};
}

}  // namespace slam::visual_geometry
