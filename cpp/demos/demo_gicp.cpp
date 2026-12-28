// gicp demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_gicp --scenario maps/scenarios/hall01_lidar_loop.yaml \
//       --params configs/registration/gicp.yaml --trace out/trace.jsonl

#include "slam/registration/gicp.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::registration::Gicp>(argc, argv); }
