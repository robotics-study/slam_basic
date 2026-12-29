#pragma once

#include <array>
#include <optional>
#include <vector>

#include "slam/core/deskew.hpp"
#include "slam/core/error_state.hpp"
#include "slam/core/kdtree.hpp"
#include "slam/core/lidar_features.hpp"
#include "slam/core/params.hpp"
#include "slam/core/types.hpp"

// The filter that FAST-LIO and FAST-LIO2 share: the error state of core/error_state, corrected by
// the distances of LiDAR points to the planes of a point map. Mirrors
// python/slam/core/lidar_inertial.py. The estimators differ in the points they take from a sweep
// and in the structure of their map; both are passed to `correct`.

namespace slam::core {

// H^T R^-1 H and H^T R^-1 r over (dtheta, dp), and the number of planes they come from.
struct Observation {
  Matrix lam;
  Vector b;
  int planes = 0;
};

// The distances of the features, seen from the pose of `nav`, to the planes of the map. `sigma`
// is their standard deviation; from `max_residual` on a feature is not used.
Observation observe(const NavState& nav, const Cloud& features,
                    const NearestPoints& tree, const Neighborhood& near, double sigma,
                    double max_residual);

// The covariance with the variance sigma^2 on the three axes of every part.
Matrix diagonal(const std::array<double, 6>& sigmas);

// The belief, and the IMU samples of the sweep in progress. The start pose defines the world frame,
// so rotation and position start without uncertainty.
class LidarInertialFilter {
 public:
  LidarInertialFilter(const ParamSet& params, const StartState& start);

  Pose3 pose() const { return {belief.state.nav.r, belief.state.nav.p}; }
  void propagate(const std::vector<ImuSample>& samples);
  // The motion during the sweep that has just ended, for the correction of its points. The last
  // sample stays, since the next sweep starts with it.
  PoseAt end_sweep();
  // The iterated update with the planes of the map nearest to `points`, which are given in the body
  // frame at the end of the sweep.
  void correct(const Cloud& points, const NearestPoints& tree);

  Belief belief;
  int planes = 0;  // used by the last correction

 private:
  ImuNoise noise_;
  Neighborhood near_;
  double sigma_, max_residual_;
  int iterations_;
  double tolerance_;
  std::vector<ImuSample> samples_;  // since the end of the previous sweep
};

}  // namespace slam::core
