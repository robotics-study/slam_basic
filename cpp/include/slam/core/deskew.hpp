#pragma once

#include <functional>
#include <vector>

#include "slam/core/strapdown.hpp"
#include "slam/core/types.hpp"

namespace slam::core {

// Motion of a sensor during one sweep, and the correction of a point cloud for it. Mirrors
// python/slam/core/deskew.py. A spinning LiDAR measures every point at its own time: `offset`
// seconds (<= 0) after the end of the sweep. A PoseAt gives the pose of the body at an offset
// in the body frame at the end of the sweep, so that applying it moves a point to where the
// sensor would have seen it at the end.
using PoseAt = std::function<Pose3(double)>;

// The points, given in the body frame at their own time, in the body frame at the end of the
// sweep. Points of equal offset must be adjacent, as in firing order.
std::vector<Vec3> deskew(const std::vector<Vec3>& points, const std::vector<double>& offset,
                         const PoseAt& pose_at);

// The pose under the constant body velocity that takes the body through `motion` (its new pose
// in its old frame) within `period`: Exp(offset / period Log(motion)).
PoseAt constant_velocity(const Pose3& motion, double period);

// The motion within `period` when the body keeps the velocity it starts with.
Pose3 first_motion(const StartState& start, double period);

// The rotation integrated backwards from the angular rate, and a translation whose velocity
// keeps the direction and the size it had in the world during `previous`, the motion of the sweep
// before. `samples` cover the sweep: the last one at `stamp`, its end. Between two samples the
// rate is the mean of both, minus the bias; before the first sample it is that of the first.
PoseAt integrated_gyro(const std::vector<ImuSample>& samples, double stamp, const Vec3& bias,
                       const Pose3& previous, double period);

// The pose from the strapdown integration run backwards from the state `end` at the end of the
// sweep (Xu & Zhang, RA-L 6(2), 2021, Sec. III-C). `samples` cover the sweep, the last one at its
// end. Every interval uses the mean of its two samples, as the forward integration does, so at a
// sample the result is the state that the forward integration passed through. Before the first
// sample its reading is kept.
PoseAt backward_propagation(const std::vector<ImuSample>& samples, const NavState& end,
                            const ImuBias& bias, const Vec3& gravity);

}  // namespace slam::core
