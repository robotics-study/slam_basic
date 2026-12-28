#include "slam/core/reprojection.hpp"

#include "slam/core/camera.hpp"
#include "slam/core/factors.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

namespace {

// Depth used for a point exactly in the plane of the camera center. The error is then huge
// but finite, and the solver rejects the step that led there.
constexpr double kTinyDepth = 1e-9;

}  // namespace

Variable point3_variable(const Vec3& point, bool fixed) {
  Variable out;
  out.value = {point[0], point[1], point[2]};
  out.dim = 3;
  out.fixed = fixed;
  return out;
}

Vec3 to_vec3(const Vector& value) { return {value[0], value[1], value[2]}; }

Vector predict_pixel(const CameraConfig& camera, const Vec3& p, bool stereo) {
  const Pixel seen = project(camera, p);
  if (stereo) return {seen.u, seen.v, seen.u - disparity(camera, p[2])};
  return {seen.u, seen.v};
}

Residual reprojection_residual(int pose_key, int point_key, const CameraConfig& camera,
                               const Vector& pixel, double sigma) {
  const bool stereo = pixel.size() == 3;
  auto evaluate = [camera, pixel, stereo](const std::vector<Vector>& values) -> Evaluation {
    const Pose3 pose = to_pose3(values[0]);
    Vec3 p = act_inverse(pose, to_vec3(values[1]));
    if (p[2] == 0.0) p[2] = kTinyDepth;
    const Vector seen = predict_pixel(camera, p, stereo);
    Matrix rows = projection_jacobian(camera, p);
    if (stereo) {
      rows.push_back({rows[0][0], rows[0][1], rows[0][2] + disparity(camera, p[2]) / p[2]});
    }
    Vector error;
    Matrix by_pose, by_point;
    for (size_t k = 0; k < pixel.size(); ++k) {
      error.push_back(pixel[k] - seen[k]);
      Vector row = pose_row(rows[k], p);
      for (double& x : row) x = -x;
      by_pose.push_back(row);
      const Vec3 world = rotate(pose.r, {-rows[k][0], -rows[k][1], -rows[k][2]});
      by_point.push_back({world[0], world[1], world[2]});
    }
    return {error, {by_pose, by_point}};
  };
  const double w = 1.0 / (sigma * sigma);
  Matrix information = zeros(static_cast<int>(pixel.size()), static_cast<int>(pixel.size()));
  for (size_t k = 0; k < pixel.size(); ++k) information[k][k] = w;
  return {{pose_key, point_key}, information, evaluate};
}

}  // namespace slam::core
