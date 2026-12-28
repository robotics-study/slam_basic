// Write a scenario's input stream as a trace, without running an estimator: run_started and
// one step_observed per step. It must match python -m slam.demos.demo_episode value for value.

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>

#include "demo_common.hpp"

int main(int argc, char** argv) {
  std::string scenario, trace;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string flag = argv[i];
    if (flag == "--scenario") scenario = argv[i + 1];
    if (flag == "--trace") trace = argv[i + 1];
  }
  if (scenario.empty() || trace.empty()) {
    std::cerr << "usage: demo_episode --scenario <yaml> --trace <jsonl>\n";
    return EXIT_FAILURE;
  }
  slam::maps::Scenario sc = slam::maps::load_scenario(scenario);
  slam::core::Episode episode = demo::episode_of(sc);
  std::ofstream fs(trace);
  if (!fs) throw std::runtime_error("demo: cannot open trace file " + trace);
  slam::core::TraceRecorder rec(fs);
  demo::start_trace(rec, "episode", scenario, {}, sc, episode);
  for (const slam::core::Step& step : episode.steps) rec.step_observed(step);
  return EXIT_SUCCESS;
}
