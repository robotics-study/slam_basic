#pragma once

// The reprojection error of one image point as a residual of the camera pose and the
// point. C++ mirror of python/slam/core/reprojection.py, same operation order.
//
// Holding the points fixed gives the pose of one camera, holding the poses fixed gives
// triangulation, and freeing both gives bundle adjustment (Triggs et al., 2000). A stereo
// observation adds the column in the right image, which is what makes the scale
// observable. Errors are measured minus predicted.

#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

Variable point3_variable(const Vec3& point, bool fixed = false);
Vec3 to_vec3(const Vector& value);
// (u, v) of a point in the camera frame, followed by u_right for a stereo pair.
Vector predict_pixel(const CameraConfig& camera, const Vec3& p, bool stereo);
// `pixel` is (u, v), or (u, v, u_right) for a stereo observation. The variables are
// T_world_camera (pose3_variable) and the world point (point3_variable). `sigma` is the
// standard deviation of every component.
Residual reprojection_residual(int pose_key, int point_key, const CameraConfig& camera,
                               const Vector& pixel, double sigma = 1.0);

}  // namespace slam::core
