// orb_slam demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_orb_slam --scenario maps/scenarios/room03_camera_loop.yaml \
//       --params configs/visual_slam/orb_slam.yaml --trace out/trace.jsonl

#include "slam/visual_slam/orb_slam.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::visual_slam::OrbSlam>(argc, argv); }
