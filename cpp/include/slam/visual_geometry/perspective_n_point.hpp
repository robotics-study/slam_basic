#pragma once

// The pose of a calibrated camera from points with known positions, the page
// "Perspective-n-Point". C++ mirror of python/slam/visual_geometry/perspective_n_point.py,
// same operation order.
//
// Three points leave up to four poses, the roots of a quartic (Grunert, 1841, in the form
// of Haralick et al., IJCV 13(3), 1994). Many points are reduced to four control points
// and a null space (Lepetit, Moreno-Noguer & Fua, EPnP, IJCV 81(2), 2009). Both only start
// the minimization of the reprojection error, and RANSAC over three-point samples removes
// wrong matches. Every pose is T_world_camera, rays are normalized image points.

#include <optional>
#include <vector>

#include "slam/core/camera.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/ransac.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_geometry {

inline constexpr int kPnpSampleSize = 3;
// Four points leave a null space of four dimensions, which is not handled.
inline constexpr size_t kMinEpnp = 5;

// --- three points ---

// Real roots of a polynomial (highest power first), ascending, a multiple root once.
// Between two roots of the derivative the polynomial is monotone, so bisection finds every
// crossing.
core::Vector real_roots(core::Vector c);

// Squared sides opposite to the points 1, 2, 3 and cosines of the angles between the rays
// that bound them.
struct Triangle {
  core::Vec3 sides{};
  core::Vec3 cosines{};
};
Triangle triangle(const std::vector<core::Vec3>& points, const std::vector<core::Point>& rays);
// Coefficients of the quartic in v = s3 / s1, highest power first.
core::Vector quartic(const Triangle& tri);
// Every triple of positive distances (s1, s2, s3) from the camera to the points.
std::vector<core::Vec3> distances(const Triangle& tri);
// Every pose from which the three world points appear on the three rays, at most four.
// Empty when the points are collinear.
std::vector<core::Pose3> p3p(const std::vector<core::Vec3>& points,
                             const std::vector<core::Point>& rays);

// --- n points ---

struct ControlPoints {
  std::vector<core::Vec3> points;     // the centroid and one point along every principal axis
  std::vector<core::Vector> weights;  // barycentric coordinates of every point, summing to 1
};
// Four control points, or three when the points lie in a plane.
ControlPoints control_points(const std::vector<core::Vec3>& points);
// Two homogeneous equations per point in the camera coordinates of the controls.
core::Matrix control_system(const ControlPoints& control, const std::vector<core::Point>& rays);
// Pose from n >= 5 points without an initial value and in time linear in n. Tries null
// spaces of one, two and three dimensions and keeps the smallest reprojection error.
std::optional<core::Pose3> epnp(const std::vector<core::Vec3>& points,
                                const std::vector<core::Point>& rays);

// --- refinement and outliers ---

// The pose with the smallest sum of squared reprojection errors near `start`.
core::Pose3 refine_pose(const core::CameraConfig& camera, const std::vector<core::Vec3>& points,
                        const std::vector<core::Pixel>& pixels, const core::Pose3& start);
// First-order covariance of (rho, phi) in the camera frame for pixel errors of standard
// deviation `sigma`. nullopt when the points do not determine the pose.
std::optional<core::Matrix> pose_covariance(const core::CameraConfig& camera,
                                            const std::vector<core::Vec3>& points,
                                            const core::Pose3& pose, double sigma);
// Distance in the image between the pixel and the projected point (px).
double pixel_error(const core::CameraConfig& camera, const core::Pose3& pose,
                   const core::Vec3& point, const core::Pixel& pixel);

struct CameraPose {
  core::Pose3 minimal;  // the three-point solution with the largest consensus set
  core::Pose3 refined;  // after minimizing the reprojection error of `inliers`
  std::vector<int> inliers;
  std::vector<core::Trial> trials;
};
// RANSAC over three-point samples, then refinement on the consensus set. The inliers are
// determined again with the refined pose until the set is stable. `threshold` is in pixels.
// nullopt when no sample is supported by four points.
std::optional<CameraPose> estimate_pose(const core::CameraConfig& camera,
                                        const std::vector<core::Vec3>& points,
                                        const std::vector<core::Pixel>& pixels, double threshold,
                                        core::Rng& rng, double confidence = 0.99,
                                        int max_trials = 1000);

}  // namespace slam::visual_geometry
