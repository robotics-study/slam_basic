// gmapping demo — assembly only (see demos/demo_common.hpp).
//
//   ./demo_gmapping --scenario maps/scenarios/loop01_scan_ring.yaml \
//       --params configs/filter_based/gmapping.yaml --trace out/trace.jsonl

#include "slam/filter_based/gmapping.hpp"
#include "demo_common.hpp"

int main(int argc, char** argv) { return demo::run<slam::filter_based::GMapping>(argc, argv); }
