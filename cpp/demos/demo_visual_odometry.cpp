// visual_odometry demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_visual_odometry --scenario maps/scenarios/room03_camera_loop.yaml \
//       --params configs/visual_slam/visual_odometry.yaml --trace out/trace.jsonl

#include "slam/visual_slam/visual_odometry.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::visual_slam::VisualOdometry>(argc, argv); }
