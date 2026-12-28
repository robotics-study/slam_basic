// graphslam demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_graphslam --scenario maps/scenarios/loop01_ring.yaml \
//       --params configs/graph_based/graphslam.yaml --trace out/trace.jsonl

#include "slam/graph_based/graphslam.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::graph_based::GraphSlam>(argc, argv); }
