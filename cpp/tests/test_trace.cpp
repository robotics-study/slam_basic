// Trace wire contract: field order, seq monotonicity, sorted maps, int/float bytes.
// The expected lines below are the C++ side of the byte contract; Python's json
// writes 5.0 where write_num writes 5 — parsed values are equal by contract.

#include <array>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "slam/core/trace.hpp"
#include "slam/core/types.hpp"

using slam::core::LandmarkEstimate;
using slam::core::LandmarkObs;
using slam::core::ParamValue;
using slam::core::Pose;
using slam::core::SensorConfig;
using slam::core::Step;
using slam::core::TraceRecorder;
using slam::core::Twist;

TEST(Trace, ExactWireFormatMatchesPython) {
  std::ostringstream os;
  TraceRecorder rec(os);
  SensorConfig sensor;
  sensor.type = "beam";
  sensor.range_max = 6.0;
  sensor.sigma_range = 0.05;
  sensor.has_beams = true;
  sensor.beams = 90;
  sensor.has_fov_deg = true;
  sensor.fov_deg = 180.0;
  // Params arrive unsorted here; the recorder must emit them sorted, exactly like
  // Python's dict(sorted(...)). Int stays int on the wire.
  std::map<std::string, ParamValue> params{{"zeta", ParamValue(1)}, {"alpha", ParamValue(2.5)}};
  rec.run_started("algo_x", "maps/scenarios/x.yaml", params, 42, sensor, nullptr);

  Step step;
  step.t = 0;
  step.gt = Pose{1.0, 2.0, 0.5};
  step.has_scan = true;
  step.scan = {slam::core::Point{0.5, 0.0}};
  rec.step_observed(step);  // odom omitted at t=0; seq increments

  rec.pose_estimated(0, Pose{1.1, 2.1, 0.4}, std::array<double, 3>{0.1, 0.1, 0.02});
  rec.run_finished({{"rpe_rmse", 0.2}, {"ate_rmse", 0.1}});  // metrics sorted
  rec.pose_estimated(1, Pose{1.0, 2.0, 0.0}, std::array<double, 3>{0.1, 0.2, 0.02}, -0.5);

  const std::vector<std::string> expected = {
      R"({"seq":0,"event":"run_started","algorithm":"algo_x","scenario":"maps/scenarios/x.yaml","params":{"alpha":2.5,"zeta":1},"seed":42,"sensor":{"type":"beam","beams":90,"fov_deg":180,"range_max":6,"sigma_range":0.05}})",
      R"({"seq":1,"event":"step_observed","t":0,"gt":[1,2,0.5],"scan":[[0.5,0]]})",
      R"({"seq":2,"event":"pose_estimated","t":0,"pose":[1.1,2.1,0.4],"cov":[0.1,0.1,0.02]})",
      R"({"seq":3,"event":"run_finished","metrics":{"ate_rmse":0.1,"rpe_rmse":0.2}})",
      R"({"seq":4,"event":"pose_estimated","t":1,"pose":[1,2,0],"cov":[0.1,0.2,0.02],"rho":-0.5})",
  };
  std::istringstream in(os.str());
  std::string line;
  size_t i = 0;
  while (std::getline(in, line)) {
    ASSERT_LT(i, expected.size()) << "extra event line: " << line;
    // A SLAM trace carries no wall-clock time — only seq + the step t.
    EXPECT_EQ(line, expected[i]);
    ++i;
  }
  EXPECT_EQ(i, expected.size());
}

TEST(Trace, StepObservedLandmarkFields) {
  std::ostringstream os;
  TraceRecorder rec(os);
  Step step;
  step.t = 3;
  step.gt = Pose{0.0, 0.0, 0.0};
  step.has_odom = true;
  step.odom = Twist{0.5, 0.0, 0.1};
  step.has_obs = true;
  step.obs = {LandmarkObs{2, 0.3, 2.5}};
  rec.step_observed(step);
  // sx/sy omitted when absent; present order fixed (id, x, y).
  rec.landmarks_updated(3, {LandmarkEstimate{2, 1.0, 2.0}});

  std::istringstream in(os.str());
  std::string line;
  ASSERT_TRUE(std::getline(in, line));
  EXPECT_EQ(line,
            R"({"seq":0,"event":"step_observed","t":3,"gt":[0,0,0],"odom":[0.5,0,0.1],"obs":[{"id":2,"bearing":0.3,"range":2.5}]})");
  ASSERT_TRUE(std::getline(in, line));
  EXPECT_EQ(line, R"({"seq":1,"event":"landmarks_updated","t":3,"estimated":[{"id":2,"x":1,"y":2}]})");

  // With sigma present the sx/sy fields ride along after y.
  std::ostringstream os2;
  TraceRecorder rec2(os2);
  LandmarkEstimate with_sigma{2, 1.0, 2.0};
  with_sigma.has_sigma = true;
  with_sigma.sx = 0.1;
  with_sigma.sy = 0.2;
  rec2.landmarks_updated(3, {with_sigma});
  EXPECT_EQ(os2.str(),
            R"({"seq":0,"event":"landmarks_updated","t":3,"estimated":[{"id":2,"x":1,"y":2,"sx":0.1,"sy":0.2}]})"
            "\n");
}

TEST(Trace, BeliefParticlesMapConstraintTrajectory) {
  // Pin the remaining event shapes (Python emits identical fields).
  std::ostringstream os;
  TraceRecorder rec(os);
  rec.belief_updated(1, {{2, 3, 0.25}});
  rec.particles_updated(1, {{0.5, 1.5, 0.25, 1.0}});
  rec.map_updated(1, {{2, 3, -0.5}});
  rec.constraint_added(0, 3, Twist{0.5, 0.0, 0.1}, true);
  rec.trajectory_found({Pose{0.0, 0.0, 0.0}, Pose{1.0, 0.0, 0.25}});

  std::istringstream in(os.str());
  std::string line;
  std::vector<std::string> lines;
  while (std::getline(in, line)) lines.push_back(line);
  ASSERT_EQ(lines.size(), 5u);
  EXPECT_EQ(lines[0], R"({"seq":0,"event":"belief_updated","t":1,"cells":[[2,3,0.25]]})");
  EXPECT_EQ(lines[1], R"({"seq":1,"event":"particles_updated","t":1,"particles":[[0.5,1.5,0.25,1]]})");
  EXPECT_EQ(lines[2], R"({"seq":2,"event":"map_updated","t":1,"cells":[[2,3,-0.5]]})");
  EXPECT_EQ(lines[3], R"({"seq":3,"event":"constraint_added","i":0,"j":3,"d":[0.5,0,0.1],"loop":true})");
  EXPECT_EQ(lines[4], R"({"seq":4,"event":"trajectory_found","poses":[[0,0,0],[1,0,0.25]]})");
}

TEST(Trace, ParticleAncestorsAndMaps) {
  std::ostringstream os;
  TraceRecorder rec(os);
  rec.particles_updated(2, {{0.5, 1.5, 0.25, 0.5}, {0.5, 1.5, 0.25, 0.5}}, std::vector<int>{0, 0});
  rec.particle_maps_updated(2, {{{4, 1.0, 2.5}, {1, 0.5, 0.25}}, {}});
  EXPECT_EQ(os.str(),
            R"({"seq":0,"event":"particles_updated","t":2,"particles":[[0.5,1.5,0.25,0.5],[0.5,1.5,0.25,0.5]],"ancestors":[0,0]})"
            "\n"
            R"({"seq":1,"event":"particle_maps_updated","t":2,"maps":[[[4,1,2.5],[1,0.5,0.25]],[]]})"
            "\n");
}

TEST(Trace, FloatsUseShortestRoundTripForm) {
  // std::format("{}") emits the shortest decimal that re-reads to the same double —
  // byte-identical to Python's repr; integers stay integer bytes (parsed equal).
  std::ostringstream os;
  TraceRecorder rec(os);
  slam::core::CellProb cell{0, 0, 0.1};
  rec.belief_updated(0, {cell});
  EXPECT_NE(os.str().find("\"cells\":[[0,0,0.1]]"), std::string::npos);
}

TEST(Trace, DetectionsAndLoops) {
  std::ostringstream os;
  TraceRecorder rec(os);
  slam::core::SensorConfig sensor;
  sensor.type = "detections";
  sensor.range_max = 6.5;
  sensor.sigma_range = 0.05;
  sensor.has_sigma_bearing = sensor.has_p_detect = sensor.has_false_rate = true;
  sensor.sigma_bearing = 0.03;
  sensor.p_detect = 0.9;
  sensor.false_rate = 1.5;
  rec.run_started("x", "s.yaml", {}, 1, sensor, nullptr);
  slam::core::Step step;
  step.t = 2;
  step.gt = {0.5, 0.5, 0.5};
  step.has_detections = true;
  step.detections = {{0.25, 1.5}, {-0.5, 2.5}};
  step.detection_ids = {3, -1};
  step.has_loops = true;
  step.loops = {{0, {0.5, 0.25, 0.125}}};
  step.loop_inliers = {false};
  rec.step_observed(step);
  EXPECT_EQ(os.str(),
            R"({"seq":0,"event":"run_started","algorithm":"x","scenario":"s.yaml","params":{},"seed":1,"sensor":{"type":"detections","range_max":6.5,"sigma_range":0.05,"sigma_bearing":0.03,"p_detect":0.9,"false_rate":1.5}})"
            "\n"
            R"({"seq":1,"event":"step_observed","t":2,"gt":[0.5,0.5,0.5],"detections":[{"bearing":0.25,"range":1.5},{"bearing":-0.5,"range":2.5}],"detection_ids":[3,-1],"loops":[{"i":0,"d":[0.5,0.25,0.125]}],"loop_inliers":[false]})"
            "\n");
}

TEST(Trace, CameraWireFormat) {
  std::ostringstream os;
  TraceRecorder rec(os);
  slam::core::SensorConfig sensor;
  sensor.type = "landmarks";
  slam::core::CameraConfig camera;
  camera.width = 640;
  camera.height = 480;
  camera.fx = 420.5;
  camera.fy = 410.5;
  camera.cx = 320.5;
  camera.cy = 240.5;
  camera.mount = {0.5, 0.25, 0.125, 0.5, 0.25, 0.125};
  camera.depth_min = 0.25;
  camera.depth_max = 7.5;
  camera.sigma_pixel = 1.5;
  camera.p_detect = 0.5;
  camera.p_outlier = 0.25;
  camera.false_rate = 0.5;
  camera.ids_given = false;
  camera.baseline = 0.125;
  camera.descriptor_flip = 0.0625;
  std::vector<slam::core::Vec3> points{{0.5, 1.5, 2.5}};
  rec.run_started("x", "s.yaml", {}, 1, sensor, nullptr, &camera, &points);
  std::string head = os.str();
  EXPECT_TRUE(head.ends_with(
      R"("camera":{"width":640,"height":480,"fx":420.5,"fy":410.5,"cx":320.5,"cy":240.5,"mount":[0.5,0.25,0.125,0.5,0.25,0.125],"depth_min":0.25,"depth_max":7.5,"sigma_pixel":1.5,"p_detect":0.5,"p_outlier":0.25,"false_rate":0.5,"ids":"hidden","baseline":0.125,"descriptor_flip":0.0625},"points":[[0.5,1.5,2.5]]})"
      "\n"))
      << head;
  os.str("");
  // A half turn about z: quaternion (0, 0, 1, 0).
  slam::core::Pose3 turned{{-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0}, {0.5, 1.5, 2.5}};
  slam::core::Step step;
  step.gt = {0.5, 0.5, 0.5};
  step.gt3 = turned;
  step.has_features = true;
  step.camera_gt = turned;
  slam::core::Descriptor words{0x1, 0xABCDEF01, 0, 0, 0, 0, 0, 0xFFFFFFFF};
  step.features = {{1.5, 2.5, 3, 0.5, words}, {3.5, 4.5, {}, {}, {}}};
  step.feature_ids = {3, -1};
  rec.step_observed(step);
  rec.pose3_estimated(0, turned);
  rec.points_updated(0, {{4, {0.5, 1.5, 2.5}}});
  EXPECT_EQ(os.str(),
            R"({"seq":1,"event":"step_observed","t":0,"gt":[0.5,0.5,0.5],"gt3":[0.5,1.5,2.5,0,0,1,0],"camera_gt":[0.5,1.5,2.5,0,0,1,0],"features":[{"u":1.5,"v":2.5,"id":3,"u_right":0.5,"descriptor":"00000001abcdef010000000000000000000000000000000000000000ffffffff"},{"u":3.5,"v":4.5}],"feature_ids":[3,-1]})"
            "\n"
            R"({"seq":2,"event":"pose3_estimated","t":0,"pose3":[0.5,1.5,2.5,0,0,1,0]})"
            "\n"
            R"({"seq":3,"event":"points_updated","t":0,"points3":[{"id":4,"x":0.5,"y":1.5,"z":2.5}]})"
            "\n");
}

TEST(Trace, ImuWireFormat) {
  std::ostringstream os;
  TraceRecorder rec(os);
  slam::core::SensorConfig sensor;
  sensor.type = "landmarks";
  sensor.every = 10;
  slam::core::ImuConfig imu{20, 0.5, 0.25, 0.125, 0.0625, {0.5, 1.5, 2.5}, {3.5, 4.5, 5.5}, 9.5};
  rec.run_started("x", "s.yaml", {}, 1, sensor, nullptr, nullptr, nullptr, 0.5, &imu);
  slam::core::Step step;
  step.gt = {0.5, 0.5, 0.5};
  step.stamp = 0.5;
  step.imu = {{0.25, {0.5, 1.5, 2.5}, {3.5, 4.5, 5.5}}};
  step.imu_gt = slam::core::ImuTruth{{0.5, 1.5, 2.5}, {3.5, 4.5, 5.5}, {6.5, 7.5, 8.5}};
  rec.step_observed(step);
  EXPECT_EQ(os.str(),
            R"({"seq":0,"event":"run_started","algorithm":"x","scenario":"s.yaml","params":{},"seed":1,"sensor":{"type":"landmarks","range_max":0,"sigma_range":0,"every":10},"tick":0.5,"imu_config":{"per_tick":20,"sigma_gyro":0.5,"sigma_accel":0.25,"sigma_gyro_walk":0.125,"sigma_accel_walk":0.0625,"gyro_bias":[0.5,1.5,2.5],"accel_bias":[3.5,4.5,5.5],"gravity":9.5}})"
            "\n"
            R"({"seq":1,"event":"step_observed","t":0,"gt":[0.5,0.5,0.5],"stamp":0.5,"imu":[[0.25,0.5,1.5,2.5,3.5,4.5,5.5]],"imu_gt":{"v":[0.5,1.5,2.5],"bg":[3.5,4.5,5.5],"ba":[6.5,7.5,8.5]}})"
            "\n");
}

TEST(Trace, LidarWireFormat) {
  std::ostringstream os;
  TraceRecorder rec(os);
  slam::core::SensorConfig sensor;
  sensor.type = "landmarks";
  slam::core::LidarConfig lidar{2, 3, {-15.0, 15.0}, 0.5, 12.5, 0.25, 0.125, {}, 2};
  rec.run_started("x", "s.yaml", {}, 1, sensor, nullptr, nullptr, nullptr, 0.5, nullptr, &lidar);
  slam::core::Step step;
  step.t = 2;
  step.gt = {0.5, 0.5, 0.5};
  step.stamp = 1.5;
  step.cloud = {12, 0, 7};
  rec.step_observed(step);
  EXPECT_EQ(os.str(),
            R"({"seq":0,"event":"run_started","algorithm":"x","scenario":"s.yaml","params":{},"seed":1,"sensor":{"type":"landmarks","range_max":0,"sigma_range":0},"tick":0.5,"lidar_config":{"rings":2,"columns":3,"elevation_deg":[-15,15],"range_min":0.5,"range_max":12.5,"sigma_range":0.25,"resolution":0.125,"mount":[0,0,0,0,0,0],"every":2}})"
            "\n"
            R"({"seq":1,"event":"step_observed","t":2,"gt":[0.5,0.5,0.5],"stamp":1.5,"cloud":[12,0,7]})"
            "\n");
}
