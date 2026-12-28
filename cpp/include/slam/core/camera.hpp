#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Pinhole camera observing the 3D points of a scenario (spec/data_formats.md, "camera
// 모델"). `project` is the measurement model algorithms share. CameraSimulator adds what a
// real front end adds to it: a limited view, occlusion, pixel noise, missed points, wrong
// matches, features that belong to no point, and bit errors in binary descriptors. All of
// its draws come from one substream, so a camera never changes the other inputs of a run.

struct Pixel {
  double u = 0.0;
  double v = 0.0;
};

// Camera axes (x right, y down, z forward) in body axes (x forward, y left, z up).
inline constexpr Pose3 kOptical{{0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0}, {0.0, 0.0, 0.0}};

// blocked(eye, point): is the point hidden from the eye by the environment?
using Blocked = std::function<bool(const Vec3&, const Vec3&)>;

// T_world_camera of a camera mounted on the body.
Pose3 camera_pose(const Pose3& body, const CameraConfig& camera);

// Pixel of the point p given in the camera frame; p[2] must be positive.
Pixel project(const CameraConfig& camera, const Vec3& p);

// The point at depth 1 on the ray of the pixel; the inverse of `project` up to depth.
Vec3 back_project(const CameraConfig& camera, const Pixel& pixel);
// Derivative of the pixel with respect to the point in the camera frame (2x3).
Matrix projection_jacobian(const CameraConfig& camera, const Vec3& p);
// Derivative of the pixel with respect to xi = (rho, phi) when the camera pose becomes
// T_world_camera Exp(xi) (2x6). The point then moves by -rho + p x phi.
Matrix pose_jacobian(const CameraConfig& camera, const Vec3& p);
// The chain rule behind pose_jacobian for one row of a derivative by the point p.
Vector pose_row(const Vector& row, const Vec3& p);

// u - u_right of a point at this depth in a rectified stereo pair. The camera must have a
// baseline.
double disparity(const CameraConfig& camera, double depth);

// Flip every bit independently with probability p < 1. Draws the gaps between flipped
// bits, which are geometric, instead of one number per bit.
Descriptor flip_bits(Rng& rng, Descriptor bits, double p);

// `config`, `points` and `descriptors` must outlive the simulator. `descriptors` may be
// empty when the camera reports none. observe(pose, step) must be called once per frame in
// order, because every call advances the substream.
class CameraSimulator {
 public:
  CameraSimulator(const CameraConfig& config, const std::vector<Vec3>& points,
                  const std::vector<Descriptor>& descriptors, Blocked blocked, long long seed);

  // Fill step.features / step.feature_ids / step.camera_gt as seen from T_world_camera.
  void observe(const Pose3& pose, Step& step);

 private:
  bool in_image(double u, double v) const;
  Pixel random_pixel();
  void observe_point(size_t point_id, const Pose3& pose, const Vec3& right_eye, Step& step);
  std::optional<double> observe_right(double u, double v, const Vec3& eye, const Vec3& point);
  Feature false_feature();

  const CameraConfig& config_;
  const std::vector<Vec3>& points_;
  const std::vector<Descriptor>& descriptors_;
  Blocked blocked_;
  Rng rng_;
};

}  // namespace slam::core
