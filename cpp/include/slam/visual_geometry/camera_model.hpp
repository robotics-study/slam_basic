#pragma once

// Lens distortion and camera calibration, the page "Camera Model and Calibration". C++
// mirror of python/slam/visual_geometry/camera_model.py, same operation order.
//
// The camera of core/camera has no lens. Here the normalized image point (x, y) =
// (X/Z, Y/Z) is first displaced by radial and tangential distortion (Brown, Photogrammetric
// Engineering 32(3), 1966) and then scaled to pixels. Calibration recovers both from
// several views of a plane with known corners (Zhang, PAMI 22(11), 2000), without a skew
// parameter.

#include <array>
#include <optional>
#include <vector>

#include "slam/core/least_squares.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"
#include "slam/visual_geometry/dlt.hpp"

namespace slam::visual_geometry {

// Focal lengths and principal point in pixels.
struct Intrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
};

struct Distortion {
  double k1 = 0.0;  // radial
  double k2 = 0.0;
  double p1 = 0.0;  // tangential
  double p2 = 0.0;
};

// Normalized image point behind the lens.
core::Point distort(const Distortion& d, double x, double y);
// Derivative of `distort`, a symmetric 2x2 matrix, as (xx, xy, yy).
std::array<double, 3> distortion_jacobian(const Distortion& d, double x, double y);
// Radius up to which r (1 + k1 r^2 + k2 r^4) increases. Beyond it the polynomial maps two
// directions to one pixel and no longer describes a lens.
double radius_limit(const Distortion& d);
// The point that `distort` maps to (xd, yd), by Newton's method. nullopt when the point
// lies outside the region that the lens model covers.
std::optional<core::Point> undistort(const Distortion& d, double xd, double yd);
// Pixel of the point p in the camera frame, p[2] > 0.
core::Point to_pixel(const Intrinsics& k, const Distortion& d, const core::Vec3& p);

// --- calibration ---

// Inner corners of a checkerboard, centered on its origin, in the plane z = 0.
std::vector<core::Point> board_corners(int cols, int rows, double square);
// Pixels of all corners seen by a camera, with Gaussian errors. `board` is T_camera_board.
std::vector<core::Point> observe_board(const Intrinsics& k, const Distortion& d,
                                       const core::Pose3& board,
                                       const std::vector<core::Point>& corners, double sigma,
                                       core::Rng& rng);
// Zhang's closed form without skew. Every view of the plane gives two equations on
// B = K^-T K^-1, which has five entries up to scale, so two views suffice. nullopt when the
// views do not determine a camera, for instance when the planes are parallel.
std::optional<Intrinsics> intrinsics_from_homographies(const std::vector<Mat3>& views);
// T_camera_board from H ~ K [r1 r2 t]. Noise makes the columns non-orthogonal, so the
// nearest rotation is returned.
core::Pose3 board_pose(const Intrinsics& k, const Mat3& h);

struct Calibration {
  Intrinsics intrinsics;
  Distortion distortion;            // k1 and k2 only
  std::vector<core::Pose3> boards;  // T_camera_board per view
  double rms = 0.0;                 // root mean square of the residual components, pixels
  core::Vector sigma;               // standard deviations of (fx, fy, cx, cy, k1, k2)
  Intrinsics closed_form;           // before the refinement
  int iterations = 0;
};

// Closed form from the homographies, then maximum likelihood by Levenberg-Marquardt over
// the intrinsics, k1, k2 and every board pose. nullopt when the closed form fails or the
// measurements do not determine all parameters.
std::optional<Calibration> calibrate(const std::vector<core::Point>& corners,
                                     const std::vector<std::vector<core::Point>>& views);

}  // namespace slam::visual_geometry
