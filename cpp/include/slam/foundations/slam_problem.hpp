#pragma once

// Uncertainty of dead reckoning, the derivation of the page "The SLAM Problem". C++
// mirror of python/slam/foundations/slam_problem.py, same operation order.
//
// Each step reports the motion u in the robot frame with an independent Gaussian error Q.
// First-order propagation gives P' = F P F^T + G Q G^T (Smith & Cheeseman, IJRR 1986).

#include <vector>

#include "slam/core/pose_gaussian.hpp"
#include "slam/core/types.hpp"

namespace slam::foundations {

// Estimates after 0, 1, ... steps. The start pose is known exactly.
std::vector<core::PoseEstimate> dead_reckoning(const core::Pose& start,
                                               const std::vector<core::Twist>& odometry,
                                               double sigma_xy, double sigma_theta);

}  // namespace slam::foundations
