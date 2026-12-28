#pragma once

#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

#include "slam/core/estimator.hpp"
#include "slam/core/metrics.hpp"
#include "slam/core/params.hpp"
#include "slam/core/sim.hpp"
#include "slam/core/trace.hpp"
#include "slam/maps/loader.hpp"

// Assembly-only scaffold shared by the demo executables: parse CLI args, wire an
// estimator to a loaded scenario, emit the trace, and print a one-line metrics
// summary. No estimation logic lives here. The two events the estimator cannot
// emit — run_started (scenario path / seed / sensor snapshot) and run_finished
// (metrics against ground truth) — are emitted here; everything between them comes
// from the estimator through the base Estimator::run template. A stochastic
// algorithm's `seed` param receives the scenario seed verbatim — sim noise and
// algorithm-internal streams then share the seed value but stay independent
// streams (spec/data_formats.md). Sensor params follow the same injection contract:
// a declared beams/fov_deg/range_max/sigma_range/sigma_bearing/p_detect/false_rate param
// is filled from the scenario's sensor block, and declaring a field the scenario lacks is
// an error.
// The start pose is known by assumption, so x0/y0/theta_deg are filled from the first
// ground-truth pose, which lets one config run on scenarios that start elsewhere.
namespace demo {

struct Args {
  std::string scenario;
  std::string params;
  std::string trace;
};

inline Args parse_args(int argc, char** argv) {
  Args a;
  auto need = [&](int& i) -> std::string {
    if (i + 1 >= argc) throw std::runtime_error("demo: missing value for " + std::string(argv[i]));
    return argv[++i];
  };
  for (int i = 1; i < argc; ++i) {
    std::string f = argv[i];
    if (f == "--scenario") {
      a.scenario = need(i);
    } else if (f == "--params") {
      a.params = need(i);
    } else if (f == "--trace") {
      a.trace = need(i);
    } else {
      throw std::runtime_error("demo: unknown flag " + f);
    }
  }
  if (a.scenario.empty() || a.params.empty() || a.trace.empty()) {
    throw std::runtime_error("demo: --scenario --params --trace are required");
  }
  return a;
}

// The input stream a scenario file defines.
inline slam::core::Episode episode_of(const slam::maps::Scenario& sc) {
  return slam::core::build_episode(sc.grid, sc.waypoints, sc.step_meters, sc.sensor,
                                   sc.has_landmarks ? &sc.landmarks : nullptr, sc.sigma_xy,
                                   sc.sigma_theta, sc.seed, sc.has_loops ? &sc.loops : nullptr,
                                   sc.has_camera ? &sc.camera : nullptr,
                                   sc.has_points ? &sc.points : nullptr,
                                   sc.has_poses3 ? &sc.poses3 : nullptr,
                                   sc.spline ? &*sc.spline : nullptr, sc.imu ? &*sc.imu : nullptr,
                                   sc.world ? &*sc.world : nullptr,
                                   sc.lidar ? &*sc.lidar : nullptr);
}

// Emit run_started with everything the scenario declares.
inline void start_trace(slam::core::TraceRecorder& rec, const std::string& algorithm,
                        const std::string& path,
                        const std::map<std::string, slam::core::ParamValue>& params,
                        const slam::maps::Scenario& sc, const slam::core::Episode& episode) {
  std::optional<double> tick;
  if (sc.spline) tick = sc.spline->tick;
  rec.run_started(algorithm, path, params, sc.seed, sc.sensor,
                  sc.has_landmarks ? &sc.landmarks : nullptr,
                  sc.has_camera ? &sc.camera : nullptr,
                  episode.has_points ? &episode.points : nullptr, tick,
                  sc.imu ? &*sc.imu : nullptr, sc.lidar ? &*sc.lidar : nullptr);
}

// The time, IMU and LiDAR params an algorithm may declare, filled from the spline, imu and
// lidar blocks.
inline void inject_motion(slam::core::ParamSet& params, const slam::maps::Scenario& sc) {
  auto inject = [&](const std::string& key, const auto& block, auto member) {
    if (!params.has(key)) return;
    if (!block) throw std::runtime_error("demo: declared '" + key + "' but the scenario has none");
    params.set(key, (*block).*member);
  };
  using slam::core::ImuConfig;
  inject("tick", sc.spline, &slam::core::SplineConfig::tick);
  inject("sigma_gyro", sc.imu, &ImuConfig::sigma_gyro);
  inject("sigma_accel", sc.imu, &ImuConfig::sigma_accel);
  inject("sigma_gyro_walk", sc.imu, &ImuConfig::sigma_gyro_walk);
  inject("sigma_accel_walk", sc.imu, &ImuConfig::sigma_accel_walk);
  inject("gravity", sc.imu, &ImuConfig::gravity);
  inject("lidar_sigma_range", sc.lidar, &slam::core::LidarConfig::sigma_range);
}

// The camera params an algorithm may declare, filled from the scenario's camera block.
inline void inject_camera(slam::core::ParamSet& params, const slam::maps::Scenario& sc) {
  auto inject = [&](const std::string& key, const auto& value) {
    if (!params.has(key)) return;
    if (!sc.has_camera)
      throw std::runtime_error("demo: declared '" + key + "' but the scenario has no camera");
    params.set(key, value);
  };
  inject("width", sc.camera.width);
  inject("height", sc.camera.height);
  inject("fx", sc.camera.fx);
  inject("fy", sc.camera.fy);
  inject("cx", sc.camera.cx);
  inject("cy", sc.camera.cy);
  inject("sigma_pixel", sc.camera.sigma_pixel);
  if (params.has("baseline") && !sc.camera.baseline.has_value())
    throw std::runtime_error("demo: declared 'baseline' but the scenario has no stereo camera");
  inject("baseline", sc.camera.baseline.value_or(0.0));
}

// One demo run: load the scenario, inject the seed, build the episode, echo +
// estimate through the shared run template, then print the one-line JSON summary —
// algorithm first, metric keys SORTED (std::map iteration), numbers written with
// the trace's write_num so both languages' stdout parses to identical values.
template <class EstimatorT>
inline int run(int argc, char** argv) {
  Args a = parse_args(argc, argv);
  slam::core::ParamSet params = slam::core::ParamSet::from_yaml(a.params);
  slam::maps::Scenario sc = slam::maps::load_scenario(a.scenario);
  // A stochastic algorithm declares its own `seed` param; the demo injects the
  // scenario seed verbatim (contract — see module header).
  if (params.has("seed")) params.set("seed", static_cast<int>(sc.seed));
  // Sensor params follow the same injection contract as seed: an algorithm sees the
  // sensor ONLY through declared params, never by reading the scenario itself.
  // Declaring a field the scenario's sensor lacks is an error — no silent defaults.
  if (params.has("beams")) {
    if (!sc.sensor.has_beams)
      throw std::runtime_error("demo: declared 'beams' but the scenario sensor has none");
    params.set("beams", static_cast<int>(sc.sensor.beams));
  }
  if (params.has("fov_deg")) {
    if (!sc.sensor.has_fov_deg)
      throw std::runtime_error("demo: declared 'fov_deg' but the scenario sensor has none");
    params.set("fov_deg", sc.sensor.fov_deg);
  }
  if (params.has("range_max")) params.set("range_max", sc.sensor.range_max);
  if (params.has("sigma_range")) params.set("sigma_range", sc.sensor.sigma_range);
  if (params.has("sigma_bearing")) {
    if (!sc.sensor.has_sigma_bearing)
      throw std::runtime_error("demo: declared 'sigma_bearing' but the scenario sensor has none");
    params.set("sigma_bearing", sc.sensor.sigma_bearing);
  }
  if (params.has("p_detect")) {
    if (!sc.sensor.has_p_detect)
      throw std::runtime_error("demo: declared 'p_detect' but the scenario sensor has none");
    params.set("p_detect", sc.sensor.p_detect);
  }
  if (params.has("false_rate")) {
    if (!sc.sensor.has_false_rate)
      throw std::runtime_error("demo: declared 'false_rate' but the scenario sensor has none");
    params.set("false_rate", sc.sensor.false_rate);
  }
  inject_camera(params, sc);
  inject_motion(params, sc);

  slam::core::Episode episode = episode_of(sc);

  const slam::core::Pose start = episode.steps.front().gt;
  if (params.has("x0")) params.set("x0", start.x);
  if (params.has("y0")) params.set("y0", start.y);
  if (params.has("theta_deg")) {
    params.set("theta_deg", start.theta * (180.0 / slam::core::kPi));  // CPython's math.degrees
  }

  EstimatorT estimator(params);
  slam::core::check_capabilities(
      estimator.name(), estimator.required_capabilities(),
      slam::core::provided_capabilities(sc.sensor, sc.has_loops ? &sc.loops : nullptr,
                                        sc.has_camera ? &sc.camera : nullptr,
                                        sc.imu ? &*sc.imu : nullptr,
                                        sc.lidar ? &*sc.lidar : nullptr));

  std::ofstream fs(a.trace);
  if (!fs) throw std::runtime_error("demo: cannot open trace file " + a.trace);
  slam::core::TraceRecorder rec(fs);
  start_trace(rec, estimator.name(), a.scenario, params.values(), sc, episode);
  slam::core::EstimateResult result = estimator.run(episode, &rec);
  std::map<std::string, double> metrics = slam::core::evaluate(result, episode);
  rec.run_finished(metrics);

  // One-line JSON on stdout (bench + web export read it).
  std::cout << "{\"algorithm\":\"" << estimator.name() << '"';
  for (const auto& [key, value] : metrics) {
    std::cout << ",\"" << key << "\":";
    slam::core::write_num(std::cout, value);
  }
  std::cout << "}\n";
  return 0;
}

}  // namespace demo
