// loam demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_loam --scenario maps/scenarios/hall01_lidar_loop.yaml \
//       --params configs/lidar_odometry/loam.yaml --trace out/trace.jsonl

#include "slam/lidar_odometry/loam.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::lidar_odometry::Loam>(argc, argv); }
