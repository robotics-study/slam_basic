#pragma once

#include <optional>
#include <string>
#include <vector>

#include "slam/core/alignment.hpp"
#include "slam/core/estimator.hpp"
#include "slam/core/kdtree.hpp"
#include "slam/core/lidar.hpp"

// gicp: Generalized ICP (Segal, Haehnel & Thrun, RSS 2009) between consecutive LiDAR scans,
// with point-to-point and point-to-plane ICP as special cases of the same residual. Mirrors
// python/slam/registration/gicp.py.
//
// A source point a and its nearest target point b are both measured with covariances C_A and
// C_B that describe the surface around them. Under the pose T the difference e = T a - b has
// covariance C_B + R C_A R^T, so the maximum likelihood pose minimizes
//
//     sum e^T M e,    M = (C_B + R C_A R^T)^-1.
//
//     point_to_point   M = I / sigma^2           (Besl & McKay 1992)
//     point_to_plane   M = n n^T / sigma^2       (Chen & Medioni 1992), n the target normal
//     gicp             C = I - (1 - sigma^2) n n^T: variance sigma^2 along the normal and
//                      1 m^2 inside the surface, for both points
//
// Every iteration pairs the points under the current pose, freezes M, and takes one
// Gauss-Newton step on T <- Exp(xi) T.

namespace slam::registration {

enum class ResidualKind { PointToPoint, PointToPlane, Gicp };

// A point cloud with the unit normal of the surface at every point: the direction in which the
// `neighbors` nearest points, itself included, spread least.
struct Surface {
  Surface(std::vector<slam::core::Vec3> points, int neighbors);

  slam::core::KdTree tree;  // owns the points
  std::vector<slam::core::Vec3> normals;
};

struct GicpSettings {
  ResidualKind residual = ResidualKind::Gicp;
  double sigma = 0.03;
  double d_max = 1.0;
  double threshold = 0.0;  // of the Cauchy loss in units of e^T M e; 0 = squared errors
  double min_information = 0.0;
  double eps = 1e-6;
  int max_iterations = 30;
};

// One linearization at `pose`.
struct GicpIteration {
  slam::core::Pose3 pose;
  double cost = 0.0;  // sum of the weighted squared errors
  int pairs = 0;
  slam::core::Matrix information;  // H of the step
  int rank = 0;                    // directions the step used
};

struct Alignment {
  slam::core::Pose3 pose;
  std::vector<GicpIteration> history;
};

// M of a pair, from the normals of the source (own frame) and of the target.
slam::core::Symmetric pair_information(ResidualKind kind, double sigma,
                                       const slam::core::Pose3& pose, const slam::core::Vec3& na,
                                       const slam::core::Vec3& nb);

// The pose of the source frame in the target frame. Fewer than six pairs leave the pose where
// it is.
Alignment align(const std::vector<slam::core::Vec3>& source,
                const std::vector<slam::core::Vec3>& normals, const Surface& target,
                const slam::core::Pose3& start, const GicpSettings& settings);

// Scan-to-scan registration of a spinning LiDAR. The start pose is given, as for every
// estimator of this section, and odometry is not read. The motion found for the previous pair
// is the initial value of the next.
class Gicp final : public slam::core::Estimator {
 public:
  explicit Gicp(slam::core::ParamSet params);

  std::string name() const override { return "gicp"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LIDAR};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  GicpSettings settings_;
  int neighbors_, stride_;
  std::optional<slam::core::Lidar> lidar_;
  slam::core::Pose3 pose_, motion_;
  std::optional<Surface> previous_;
  std::vector<slam::core::Pose> poses_;
};

}  // namespace slam::registration
