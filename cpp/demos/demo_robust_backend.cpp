// robust_backend demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_robust_backend --scenario maps/scenarios/loop01_wrong_loops.yaml \
//       --params configs/graph_based/robust_backend.yaml --trace out/trace.jsonl

#include "slam/graph_based/robust_backend.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::graph_based::RobustBackend>(argc, argv); }
