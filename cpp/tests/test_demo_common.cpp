// The demo scaffolding: camera parameter injection and the capability check — the C++
// mirror of python/tests/test_demo_episode.py.

#include <map>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../demos/demo_common.hpp"
#include "test_util.hpp"

namespace {

std::map<std::string, slam::core::ParamValue> seen;
slam::core::Capability needed = slam::core::Capability::CAMERA;

// Declares one param and records the value the demo injected.
class Probe : public slam::core::Estimator {
 public:
  using Estimator::Estimator;
  std::string name() const override { return "probe"; }
  std::set<slam::core::Capability> required_capabilities() const override {
    return {needed};
  }
  void update(const slam::core::Step& step, slam::core::TraceRecorder*) override {
    result_.poses.push_back(step.gt);
  }
  slam::core::EstimateResult finalize(slam::core::TraceRecorder*) override {
    seen = params_.values();
    return result_;
  }

 private:
  slam::core::EstimateResult result_;
};

void run_probe(const std::string& scenario, const std::string& key, const std::string& type) {
  std::string params = slam::test::write_temp(
      "probe.yaml", "algorithm: probe\nsection: filtering\nscenarios: []\nparams:\n  - name: " +
                        key + "\n    type: " + type + "\n    default: 1\n    description: probe\n");
  std::vector<std::string> args{
      "demo", "--scenario", slam::test::repo_path("maps/scenarios/" + scenario + ".yaml"),
      "--params", params, "--trace", slam::test::write_temp("probe.jsonl", "")};
  std::vector<char*> argv;
  for (std::string& a : args) argv.push_back(a.data());
  demo::run<Probe>(static_cast<int>(argv.size()), argv.data());
}

}  // namespace

TEST(DemoCommon, InjectsCameraParams) {
  run_probe("room03_camera_loop", "baseline", "float");
  EXPECT_EQ(std::get<double>(seen.at("baseline")), 0.12);
  run_probe("room03_two_views", "fx", "float");
  EXPECT_EQ(std::get<double>(seen.at("fx")), 420.0);
  run_probe("room03_two_views", "width", "int");
  EXPECT_EQ(std::get<int>(seen.at("width")), 640);
}

TEST(DemoCommon, RejectsWhatTheScenarioLacks) {
  EXPECT_THROW(run_probe("room03_two_views", "baseline", "float"), std::runtime_error);
  EXPECT_THROW(run_probe("office01_landmarks", "fx", "float"), std::runtime_error);
  // No camera param declared, but the estimator needs a camera.
  EXPECT_THROW(run_probe("office01_landmarks", "seed", "int"), std::runtime_error);
}

TEST(DemoCommon, InjectsTimeAndImuParams) {
  needed = slam::core::Capability::IMU;
  run_probe("room03_imu_walk", "tick", "float");
  EXPECT_EQ(std::get<double>(seen.at("tick")), 0.1);
  run_probe("room03_imu_walk", "sigma_accel", "float");
  EXPECT_EQ(std::get<double>(seen.at("sigma_accel")), 0.02);
  run_probe("hall01_lidar_loop", "lidar_sigma_range", "float");
  EXPECT_EQ(std::get<double>(seen.at("lidar_sigma_range")), 0.02);
  EXPECT_THROW(run_probe("office01_landmarks", "gravity", "float"), std::runtime_error);
  EXPECT_THROW(run_probe("office01_landmarks", "seed", "int"), std::runtime_error);
  needed = slam::core::Capability::CAMERA;
}

TEST(DemoCommon, InjectsTheSensorAndTheStartPose) {
  auto value = [](const std::string& scenario, const std::string& key) {
    run_probe(scenario, key, "float");
    return std::get<double>(seen.at(key));
  };
  needed = slam::core::Capability::BEAM;
  run_probe("office01_tour", "beams", "int");
  EXPECT_GT(std::get<int>(seen.at("beams")), 1);
  EXPECT_GT(value("office01_tour", "fov_deg"), 0.0);
  EXPECT_THROW(value("office01_tour", "sigma_bearing"), std::runtime_error);
  needed = slam::core::Capability::DETECTIONS;
  EXPECT_GT(value("office01_unknown_ids", "sigma_bearing"), 0.0);
  EXPECT_GT(value("office01_unknown_ids", "p_detect"), 0.0);
  EXPECT_GT(value("office01_unknown_ids", "false_rate"), 0.0);
  EXPECT_EQ(value("office01_unknown_ids", "theta_deg"), 0.0);
  needed = slam::core::Capability::LANDMARKS;
  EXPECT_THROW(run_probe("office01_landmarks", "beams", "int"), std::runtime_error);
  for (const char* key : {"fov_deg", "p_detect", "false_rate"}) {
    EXPECT_THROW(value("office01_landmarks", key), std::runtime_error) << key;
  }
  needed = slam::core::Capability::CAMERA;
}
