// error_state_kf demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_error_state_kf --scenario maps/scenarios/room03_camera_imu.yaml \
//       --params configs/inertial/error_state_kf.yaml --trace out/trace.jsonl

#include "slam/inertial/error_state_kf.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::inertial::ErrorStateKf>(argc, argv); }
