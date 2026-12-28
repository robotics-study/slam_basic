#include "slam/foundations/slam_problem.hpp"

namespace slam::foundations {

using core::Matrix;
using core::Pose;
using core::PoseEstimate;
using core::Twist;

std::vector<PoseEstimate> dead_reckoning(const Pose& start, const std::vector<Twist>& odometry,
                                         double sigma_xy, double sigma_theta) {
  Matrix q = core::zeros(3, 3);
  q[0][0] = q[1][1] = sigma_xy * sigma_xy;
  q[2][2] = sigma_theta * sigma_theta;
  std::vector<PoseEstimate> out{{start, core::zeros(3, 3)}};
  for (const Twist& u : odometry) out.push_back(core::propagate(out.back(), u, q));
  return out;
}

}  // namespace slam::foundations
