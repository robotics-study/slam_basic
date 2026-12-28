#include "slam/core/estimator.hpp"

#include <stdexcept>

namespace slam::core {
namespace {

std::string listing(const std::set<Capability>& caps) {
  // Sorted by name, not by enum order, so the message equals Python's.
  std::set<std::string> names;
  for (Capability c : caps) names.insert(to_string(c));
  std::string out;
  for (const std::string& n : names) out += (out.empty() ? "" : ", ") + n;
  return out;
}

}  // namespace

std::set<Capability> provided_capabilities(const SensorConfig& sensor,
                                           const LoopClosureConfig* loops,
                                           const CameraConfig* camera,
                                           const ImuConfig* imu, const LidarConfig* lidar) {
  std::set<Capability> provided{capability_from(sensor.type)};
  if (loops != nullptr) provided.insert(Capability::LOOP_CLOSURES);
  if (imu != nullptr) provided.insert(Capability::IMU);
  if (lidar != nullptr) provided.insert(Capability::LIDAR);
  if (camera != nullptr) {
    provided.insert(Capability::CAMERA);
    if (camera->ids_given) provided.insert(Capability::CAMERA_IDS);
    if (camera->baseline.has_value()) provided.insert(Capability::CAMERA_STEREO);
    if (camera->descriptor_flip.has_value()) provided.insert(Capability::CAMERA_DESCRIPTORS);
  }
  return provided;
}

void check_capabilities(const std::string& name, const std::set<Capability>& required,
                        const std::set<Capability>& provided) {
  std::set<Capability> primary, lacking;
  bool primary_met = false;
  for (Capability c : required) {
    if (is_primary_sensor(c)) {
      primary.insert(c);
      primary_met = primary_met || provided.count(c) > 0;
    } else if (!provided.count(c)) {
      lacking.insert(c);
    }
  }
  if (!primary_met) lacking.insert(primary.begin(), primary.end());
  if (!lacking.empty()) {
    throw std::runtime_error(name + " needs " + listing(lacking) + "; the scenario provides " +
                             listing(provided));
  }
}

EstimateResult Estimator::run(const Episode& episode, TraceRecorder* recorder) {
  // The shared template: every input Step is echoed to the trace BEFORE the
  // estimator sees it (algorithms never emit step_observed themselves).
  episode_ = &episode;
  for (const Step& step : episode.steps) {
    if (recorder != nullptr) recorder->step_observed(step);
    update(step, recorder);
  }
  return finalize(recorder);
}

}  // namespace slam::core
