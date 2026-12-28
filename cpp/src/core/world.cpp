#include "slam/core/world.hpp"

#include <cmath>

namespace slam::core {
namespace {

// A ray parallel to a surface divides by zero. The infinity or NaN that results fails the
// comparisons in cast(), which makes it a miss.

double plane_range(const Plane& plane, const Vec3& o, const Vec3& d) {
  const Vec3& n = plane.normal;
  double along = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
  return (plane.offset - (n[0] * o[0] + n[1] * o[1] + n[2] * o[2])) / along;
}

double box_range(const Box3& box, const Vec3& o, const Vec3& d) {
  double near = -INFINITY;
  double far = INFINITY;
  for (size_t k = 0; k < 3; ++k) {
    if (d[k] == 0.0) {
      if (o[k] < box.low[k] || o[k] > box.high[k]) return INFINITY;
      continue;
    }
    double a = (box.low[k] - o[k]) / d[k];
    double b = (box.high[k] - o[k]) / d[k];
    double enter = a < b ? a : b;
    double leave = a < b ? b : a;
    if (enter > near) near = enter;
    if (leave < far) far = leave;
  }
  return near <= far ? near : INFINITY;
}

double pole_range(const Pole& pole, const Vec3& o, const Vec3& d) {
  double x = o[0] - pole.x;
  double y = o[1] - pole.y;
  double a = d[0] * d[0] + d[1] * d[1];
  double b = x * d[0] + y * d[1];
  double q = x * x + y * y - pole.radius * pole.radius;
  double r = (-b - std::sqrt(b * b - a * q)) / a;
  double z = o[2] + r * d[2];
  return pole.z_min <= z && z <= pole.z_max ? r : INFINITY;
}

}  // namespace

double World::cast(const Vec3& o, const Vec3& d) const {
  double nearest = INFINITY;
  auto keep_nearer = [&nearest](double r) {
    if (r > 0.0 && r < nearest) nearest = r;
  };
  for (const Plane& plane : config_.planes) keep_nearer(plane_range(plane, o, d));
  for (const Box3& box : config_.boxes) keep_nearer(box_range(box, o, d));
  for (const Pole& pole : config_.poles) keep_nearer(pole_range(pole, o, d));
  return nearest;
}

bool World::blocked(const Vec3& eye, const Vec3& point) const {
  double dx = point[0] - eye[0], dy = point[1] - eye[1], dz = point[2] - eye[2];
  double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
  return cast(eye, {dx / dist, dy / dist, dz / dist}) < dist;
}

}  // namespace slam::core
