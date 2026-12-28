#pragma once

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/alignment.hpp"
#include "slam/core/estimator.hpp"
#include "slam/core/kdtree.hpp"
#include "slam/core/lidar.hpp"
#include "slam/core/lidar_features.hpp"

// loam: LiDAR odometry and mapping with edge and plane features (Zhang & Singh, LOAM, RSS
// 2014), and the ground-based variant of Shan & Englot (LeGO-LOAM, IROS 2018). Mirrors
// python/slam/lidar_odometry/loam.py, where the three stages (features, odometry at the rate
// of the sweeps, mapping at a lower rate) are described.
//
// Point-to-line and point-to-plane distances are e^T P e with the projectors P = I - u u^T and
// P = n n^T, so both stages share the normal equations of core/alignment.

namespace slam::lidar_odometry {

using slam::core::Cloud;
using slam::core::Features;
using slam::core::Pair;

// Returns below the sensor whose connection to the return one ring higher or lower in the same
// column rises by at most 10 degrees.
std::vector<bool> ground_returns(const Cloud& points, const std::vector<int>& ring,
                                 const std::vector<int>& column, int rings);

// Lines through the nearest edge point of the previous sweep and the nearest one on another
// ring close to it. `ring` belongs to the points of `tree`.
std::vector<Pair> line_pairs(const Cloud& y, const std::vector<int>& ring,
                             const slam::core::KdTree& tree, double d_max);
// Planes through the nearest plane point of the previous sweep, the next one on its ring and
// the nearest one on another ring close to it.
std::vector<Pair> plane_pairs(const Cloud& y, const std::vector<int>& ring,
                              const slam::core::KdTree& tree, double d_max);

// Settings of the iterations.
struct Solver {
  std::array<double, 2> sigma{};  // standard deviation of the distance to a line, to a plane
  double cutoff = 0.0;            // multiple of sigma from which the bisquare weight is zero
  double min_information = 0.0;
  double eps = 0.0;
  int max_iterations = 0;
};

struct Solution {
  slam::core::Pose3 pose;
  std::vector<slam::core::Pose3> poses;  // before every iteration
  std::array<int, 2> pairs{};            // lines and planes of the last iteration
  int rank = 0;
  slam::core::Matrix information;  // H of the last iteration, divided by its total weight
};

// Edge features, then plane features.
using Clouds = std::array<Cloud, 2>;
using Place = std::function<Clouds(const slam::core::Pose3&)>;
using FindPairs = std::function<std::vector<Pair>(const Cloud&, bool line)>;

// Iterate from `start`. `place` maps the features with a pose, and `pair(y, line)` finds their
// lines or planes. Points are paired again in every iteration. `share` is the part of the sweep
// after which each feature was measured: when the motion changes by xi, the point moves by
// share * xi. A step rotates about the initial position: about a distant origin, a small
// rotation would move the points almost like a translation, and the two could not be told apart
// in H.
Solution align(const slam::core::Pose3& start, const Place& place, const FindPairs& pair,
               const std::array<std::vector<double>, 2>& share, const Solver& solver,
               bool two_steps = false);

// LiDAR odometry at the rate of the sweeps and mapping at a lower rate. The start pose is given
// and odometry is not read.
class Loam final : public slam::core::Estimator {
 public:
  explicit Loam(slam::core::ParamSet params);

  std::string name() const override { return "loam"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {slam::core::Capability::LIDAR};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder* recorder) override;
  slam::core::EstimateResult finalize(slam::core::TraceRecorder* recorder) override;

 private:
  // Targets of the previous sweep, corrected to its end.
  struct Sweep {
    slam::core::KdTree edges, planes;
    std::vector<int> edge_ring, plane_ring;
  };

  void add(const std::vector<slam::core::LidarPoint>& returns);
  Solution odometry(const Cloud& points, const std::vector<double>& offset,
                    const Features& features) const;
  void mapping(const Cloud& corrected, const Features& features);

  bool lego_, joint_;
  int window_, map_every_;
  double threshold_, d_max_;
  std::array<double, 2> voxel_;
  Solver odometry_solver_, map_solver_;
  std::optional<slam::core::Lidar> lidar_;
  double period_ = 0.0;
  slam::core::Pose3 motion_;
  slam::core::Pose3 odometry_;    // pose by odometry alone, in the frame of the start
  slam::core::Pose3 correction_;  // world pose of that frame, revised by the mapping
  std::optional<Sweep> previous_;
  int sweeps_ = 0;
  Clouds map_;
  std::vector<slam::core::Pose> poses_;
};

}  // namespace slam::lidar_odometry
