// fastslam_1 demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_fastslam_1 --scenario maps/scenarios/office01_landmarks.yaml \
//       --params configs/filter_based/fastslam_1.yaml --trace out/trace.jsonl

#include "slam/filter_based/fastslam_1.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::filter_based::FastSlam1>(argc, argv); }
