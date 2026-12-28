// ekf_localization demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_ekf_localization --scenario maps/scenarios/office01_landmarks.yaml \
//       --params configs/filtering/ekf_localization.yaml --trace out/trace.jsonl

#include "slam/filtering/ekf_localization.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::filtering::EkfLocalization>(argc, argv); }
