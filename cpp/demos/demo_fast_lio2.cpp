// fast_lio2 demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_fast_lio2 --scenario maps/scenarios/hall01_lidar_loop.yaml \
//       --params configs/lidar_odometry/fast_lio2.yaml --trace out/trace.jsonl

#include "slam/lidar_odometry/fast_lio2.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::lidar_odometry::FastLio2>(argc, argv); }
