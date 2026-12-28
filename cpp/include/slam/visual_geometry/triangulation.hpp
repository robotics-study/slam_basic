#pragma once

// A 3D point from its images in several cameras with known poses, and how certain it is.
// C++ mirror of python/slam/visual_geometry/triangulation.py, same operation order.
//
// Linear triangulation is a null vector, the maximum likelihood estimate minimizes the
// reprojection error (Hartley & Zisserman, Multiple View Geometry, 2nd ed., ch. 12), and
// the inverse depth stays Gaussian where the depth does not (Civera, Davison & Montiel,
// T-RO 24(5), 2008).

#include <optional>
#include <utility>
#include <vector>

#include "slam/core/camera.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_geometry {

// World point from its normalized image points in two or more cameras (T_world_camera).
// Minimizes the algebraic error. nullopt when the rays are parallel.
std::optional<core::Vec3> triangulate(const std::vector<core::Pose3>& cameras,
                                      const std::vector<core::Point>& points);
// The point with the smallest sum of squared reprojection errors near `start`.
core::Vec3 refine(const std::vector<core::Pose3>& cameras, const core::CameraConfig& camera,
                  const std::vector<core::Pixel>& pixels, const core::Vec3& start);
// Root mean square of the pixel residual components.
double reprojection_error(const std::vector<core::Pose3>& cameras, const core::CameraConfig& camera,
                          const std::vector<core::Pixel>& pixels, const core::Vec3& point);
// First-order covariance of the estimated point for pixel errors of standard deviation
// `sigma`: the inverse of sum J^T J / sigma^2. nullopt for parallel rays.
std::optional<core::Matrix> point_covariance(const std::vector<core::Pose3>& cameras,
                                             const core::CameraConfig& camera, double sigma,
                                             const core::Vec3& point);
// Angle between the rays from the two camera centers to the point (rad).
double parallax(const core::Pose3& first, const core::Pose3& second, const core::Vec3& point);

// --- depth and inverse depth ---

// Standard deviation of 1 / z from two parallel cameras. The disparity f b / z has the
// standard deviation sqrt(2) sigma and is linear in 1 / z, so z does not matter.
double inverse_depth_std(double baseline, double focal, double sigma);
// The same for the depth itself, to first order.
double depth_std(double depth, double baseline, double focal, double sigma);
// Depths (near, far) whose inverse lies within k standard deviations of rho. The far end
// is infinite when that interval contains zero.
std::pair<double, double> depth_interval(double rho, double std_dev, double k);

// rho such that the point (p, 1) / rho of the first camera appears at q in the second.
// With m = (p, 1), the image of R m + rho t is q, which is linear in rho. Zero is a point
// at infinity. nullopt at the epipole, where every depth gives the same image.
std::optional<double> inverse_depth(const core::Pose3& second_from_first, const core::Point& p,
                                    const core::Point& q);
// Whether the point seen at p and q has positive depth in both cameras.
bool in_front_of_both(const core::Pose3& second_from_first, const core::Point& p,
                      const core::Point& q);

}  // namespace slam::visual_geometry
