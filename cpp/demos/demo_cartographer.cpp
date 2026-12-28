// cartographer demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_cartographer --scenario maps/scenarios/loop01_scan_ring.yaml \
//       --params configs/graph_based/cartographer.yaml --trace out/trace.jsonl

#include "slam/graph_based/cartographer.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::graph_based::Cartographer>(argc, argv); }
