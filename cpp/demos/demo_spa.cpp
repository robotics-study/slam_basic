// spa demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_spa --scenario maps/scenarios/loop01_ring.yaml \
//       --params configs/graph_based/spa.yaml --trace out/trace.jsonl

#include "slam/graph_based/spa.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::graph_based::Spa>(argc, argv); }
