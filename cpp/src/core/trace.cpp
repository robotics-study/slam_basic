#include "slam/core/trace.hpp"

#include <cmath>
#include <format>

#include "slam/core/se3.hpp"

namespace slam::core {
namespace {

void write_str(std::ostream& os, const std::string& s) {
  os << '"';
  for (char c : s) {
    switch (c) {
      case '"': os << "\\\""; break;
      case '\\': os << "\\\\"; break;
      case '\n': os << "\\n"; break;
      case '\t': os << "\\t"; break;
      case '\r': os << "\\r"; break;
      default: os << c;
    }
  }
  os << '"';
}

void write_point(std::ostream& os, const Point& p) {
  os << '[';
  write_num(os, p.x);
  os << ',';
  write_num(os, p.y);
  os << ']';
}

void write_pose(std::ostream& os, const Pose& p) {
  os << '[';
  write_num(os, p.x);
  os << ',';
  write_num(os, p.y);
  os << ',';
  write_num(os, p.theta);
  os << ']';
}

void write_twist(std::ostream& os, const Twist& d) {
  os << '[';
  write_num(os, d.dx);
  os << ',';
  write_num(os, d.dy);
  os << ',';
  write_num(os, d.dtheta);
  os << ']';
}

template <class Values>
void write_list(std::ostream& os, const Values& values) {
  os << '[';
  for (size_t i = 0; i < values.size(); ++i) {
    if (i) os << ',';
    write_num(os, values[i]);
  }
  os << ']';
}

// [x, y, z, qx, qy, qz, qw]
void write_pose3(std::ostream& os, const Pose3& p) {
  Quaternion q = to_quaternion(p.r);
  write_list(os, std::array<double, 7>{p.t[0], p.t[1], p.t[2], q[0], q[1], q[2], q[3]});
}

void write_feature(std::ostream& os, const Feature& f) {
  os << "{\"u\":";
  write_num(os, f.u);
  os << ",\"v\":";
  write_num(os, f.v);
  if (f.id.has_value()) os << ",\"id\":" << *f.id;
  if (f.u_right.has_value()) {
    os << ",\"u_right\":";
    write_num(os, *f.u_right);
  }
  if (f.descriptor.has_value()) {
    os << ",\"descriptor\":\"";
    for (std::uint32_t word : *f.descriptor) os << std::format("{:08x}", word);
    os << '"';
  }
  os << '}';
}

// The scenario's camera block with its defaults filled in, in the spec's key order.
void write_camera(std::ostream& os, const CameraConfig& c) {
  auto field = [&os](const char* key, double value) {
    os << ",\"" << key << "\":";
    write_num(os, value);
  };
  os << "{\"width\":" << c.width << ",\"height\":" << c.height;
  field("fx", c.fx);
  field("fy", c.fy);
  field("cx", c.cx);
  field("cy", c.cy);
  os << ",\"mount\":";
  write_list(os, c.mount);
  field("depth_min", c.depth_min);
  field("depth_max", c.depth_max);
  field("sigma_pixel", c.sigma_pixel);
  field("p_detect", c.p_detect);
  field("p_outlier", c.p_outlier);
  field("false_rate", c.false_rate);
  os << ",\"ids\":\"" << (c.ids_given ? "given" : "hidden") << '"';
  if (c.baseline.has_value()) field("baseline", *c.baseline);
  if (c.descriptor_flip.has_value()) field("descriptor_flip", *c.descriptor_flip);
  if (c.every != 1) os << ",\"every\":" << c.every;
  os << '}';
}

// The scenario's imu block with its defaults filled in, in the spec's key order.
void write_imu(std::ostream& os, const ImuConfig& c) {
  auto field = [&os](const char* key, double value) {
    os << ",\"" << key << "\":";
    write_num(os, value);
  };
  os << "{\"per_tick\":" << c.per_tick;
  field("sigma_gyro", c.sigma_gyro);
  field("sigma_accel", c.sigma_accel);
  field("sigma_gyro_walk", c.sigma_gyro_walk);
  field("sigma_accel_walk", c.sigma_accel_walk);
  os << ",\"gyro_bias\":";
  write_list(os, c.gyro_bias);
  os << ",\"accel_bias\":";
  write_list(os, c.accel_bias);
  field("gravity", c.gravity);
  os << '}';
}

// The scenario's lidar block with its defaults filled in, in the spec's key order.
void write_lidar(std::ostream& os, const LidarConfig& c) {
  auto field = [&os](const char* key, double value) {
    os << ",\"" << key << "\":";
    write_num(os, value);
  };
  os << "{\"rings\":" << c.rings << ",\"columns\":" << c.columns << ",\"elevation_deg\":";
  write_list(os, c.elevation_deg);
  field("range_min", c.range_min);
  field("range_max", c.range_max);
  field("sigma_range", c.sigma_range);
  field("resolution", c.resolution);
  os << ",\"mount\":";
  write_list(os, c.mount);
  os << ",\"every\":" << c.every << '}';
}

// Samples as [stamp, gx, gy, gz, ax, ay, az], then the truth at the stamp of the step.
void write_imu_step(std::ostream& os, const Step& step) {
  os << ",\"imu\":[";
  for (size_t i = 0; i < step.imu.size(); ++i) {
    const ImuSample& s = step.imu[i];
    if (i) os << ',';
    write_list(os, std::array<double, 7>{s.stamp, s.gyro[0], s.gyro[1], s.gyro[2], s.accel[0],
                                         s.accel[1], s.accel[2]});
  }
  os << "],\"imu_gt\":{\"v\":";
  write_list(os, step.imu_gt->velocity);
  os << ",\"bg\":";
  write_list(os, step.imu_gt->gyro_bias);
  os << ",\"ba\":";
  write_list(os, step.imu_gt->accel_bias);
  os << '}';
}

void write_param(std::ostream& os, const ParamValue& v) {
  std::visit(
      [&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, bool>) {
          os << (v ? "true" : "false");
        } else if constexpr (std::is_same_v<T, int>) {
          os << v;
        } else if constexpr (std::is_same_v<T, double>) {
          write_num(os, v);
        } else {
          write_str(os, v);
        }
      },
      v);
}

}  // namespace

void write_num(std::ostream& os, double v) {
  // Integral values emit integer bytes (Python's json writes 5.0 where this writes
  // 5 — parsed values are equal); everything else takes std::format's default float
  // format: the shortest decimal that re-reads to the same double, exactly what
  // Python's repr emits.
  if (std::isfinite(v) && std::abs(v) < 9e15 && v == std::floor(v)) {
    os << static_cast<long long>(v);
  } else {
    os << std::format("{}", v);
  }
}

void TraceRecorder::begin_event(const char* event) {
  // No wall-clock field: a SLAM trace is ordered by seq alone (see header).
  os_ << "{\"seq\":" << seq_++ << ",\"event\":\"" << event << '"';
}

void TraceRecorder::end_event() { os_ << "}\n"; }

void TraceRecorder::run_started(const std::string& algorithm, const std::string& scenario,
                               const std::map<std::string, ParamValue>& params, long long seed,
                               const SensorConfig& sensor,
                               const std::vector<Point>* landmarks,
                               const CameraConfig* camera, const std::vector<Vec3>* points,
                               const std::optional<double>& tick, const ImuConfig* imu,
                               const LidarConfig* lidar) {
  begin_event("run_started");
  os_ << ",\"algorithm\":";
  write_str(os_, algorithm);
  os_ << ",\"scenario\":";
  write_str(os_, scenario);
  // std::map iterates sorted by key — the Python recorder sorts explicitly to match.
  os_ << ",\"params\":{";
  bool first = true;
  for (const auto& [k, v] : params) {
    if (!first) os_ << ',';
    first = false;
    write_str(os_, k);
    os_ << ':';
    write_param(os_, v);
  }
  os_ << '}';
  os_ << ",\"seed\":" << seed;
  // The sensor block keeps the scenario yaml's fixed field order (optional keys omitted).
  os_ << ",\"sensor\":{\"type\":";
  write_str(os_, sensor.type);
  if (sensor.has_beams) {
    os_ << ",\"beams\":" << sensor.beams;
    os_ << ",\"fov_deg\":";
    write_num(os_, sensor.fov_deg);
  }
  os_ << ",\"range_max\":";
  write_num(os_, sensor.range_max);
  os_ << ",\"sigma_range\":";
  write_num(os_, sensor.sigma_range);
  if (sensor.has_sigma_bearing) {
    os_ << ",\"sigma_bearing\":";
    write_num(os_, sensor.sigma_bearing);
  }
  if (sensor.has_p_detect) {
    os_ << ",\"p_detect\":";
    write_num(os_, sensor.p_detect);
  }
  if (sensor.has_false_rate) {
    os_ << ",\"false_rate\":";
    write_num(os_, sensor.false_rate);
  }
  if (sensor.every != 1) os_ << ",\"every\":" << sensor.every;
  os_ << '}';
  if (landmarks != nullptr) {
    os_ << ",\"landmarks\":[";
    for (size_t i = 0; i < landmarks->size(); ++i) {
      if (i) os_ << ',';
      write_point(os_, (*landmarks)[i]);
    }
    os_ << ']';
  }
  if (camera != nullptr) {
    os_ << ",\"camera\":";
    write_camera(os_, *camera);
  }
  if (points != nullptr) {
    os_ << ",\"points\":[";
    for (size_t i = 0; i < points->size(); ++i) {
      if (i) os_ << ',';
      write_list(os_, (*points)[i]);
    }
    os_ << ']';
  }
  if (tick.has_value()) {
    os_ << ",\"tick\":";
    write_num(os_, *tick);
  }
  if (imu != nullptr) {
    os_ << ",\"imu_config\":";
    write_imu(os_, *imu);
  }
  if (lidar != nullptr) {
    os_ << ",\"lidar_config\":";
    write_lidar(os_, *lidar);
  }
  end_event();
}

void TraceRecorder::step_observed(const Step& step) {
  begin_event("step_observed");
  os_ << ",\"t\":" << step.t << ",\"gt\":";
  write_pose(os_, step.gt);
  if (step.has_odom) {
    os_ << ",\"odom\":";
    write_twist(os_, step.odom);
  }
  if (step.has_scan) {
    os_ << ",\"scan\":[";
    for (size_t i = 0; i < step.scan.size(); ++i) {
      if (i) os_ << ',';
      write_point(os_, step.scan[i]);
    }
    os_ << ']';
  }
  if (step.has_obs) {
    os_ << ",\"obs\":[";
    for (size_t i = 0; i < step.obs.size(); ++i) {
      const LandmarkObs& o = step.obs[i];
      if (i) os_ << ',';
      os_ << "{\"id\":" << o.id << ",\"bearing\":";
      write_num(os_, o.bearing);
      os_ << ",\"range\":";
      write_num(os_, o.range);
      os_ << '}';
    }
    os_ << ']';
  }
  if (step.has_detections) {
    os_ << ",\"detections\":[";
    for (size_t i = 0; i < step.detections.size(); ++i) {
      if (i) os_ << ',';
      os_ << "{\"bearing\":";
      write_num(os_, step.detections[i].bearing);
      os_ << ",\"range\":";
      write_num(os_, step.detections[i].range);
      os_ << '}';
    }
    os_ << "],\"detection_ids\":[";
    for (size_t i = 0; i < step.detection_ids.size(); ++i) {
      os_ << (i ? "," : "") << step.detection_ids[i];
    }
    os_ << ']';
  }
  if (step.has_loops) {
    os_ << ",\"loops\":[";
    for (size_t i = 0; i < step.loops.size(); ++i) {
      const LoopClosure& c = step.loops[i];
      os_ << (i ? "," : "") << "{\"i\":" << c.i << ",\"d\":";
      write_twist(os_, c.d);
      os_ << '}';
    }
    os_ << "],\"loop_inliers\":[";
    for (size_t i = 0; i < step.loop_inliers.size(); ++i) {
      os_ << (i ? "," : "") << (step.loop_inliers[i] ? "true" : "false");
    }
    os_ << ']';
  }
  if (step.gt3.has_value()) {
    os_ << ",\"gt3\":";
    write_pose3(os_, *step.gt3);
  }
  if (step.has_features) {
    os_ << ",\"camera_gt\":";
    write_pose3(os_, step.camera_gt);
    os_ << ",\"features\":[";
    for (size_t i = 0; i < step.features.size(); ++i) {
      if (i) os_ << ',';
      write_feature(os_, step.features[i]);
    }
    os_ << "],\"feature_ids\":[";
    for (size_t i = 0; i < step.feature_ids.size(); ++i) {
      os_ << (i ? "," : "") << step.feature_ids[i];
    }
    os_ << ']';
  }
  if (step.stamp.has_value()) {
    os_ << ",\"stamp\":";
    write_num(os_, *step.stamp);
  }
  if (step.imu_gt.has_value()) write_imu_step(os_, step);
  if (step.cloud.has_value()) {
    os_ << ",\"cloud\":[";
    for (size_t i = 0; i < step.cloud->size(); ++i) os_ << (i ? "," : "") << (*step.cloud)[i];
    os_ << ']';
  }
  end_event();
}

void TraceRecorder::pose_estimated(int t, const Pose& pose,
                                   const std::optional<std::array<double, 3>>& cov,
                                   const std::optional<double>& rho) {
  begin_event("pose_estimated");
  os_ << ",\"t\":" << t << ",\"pose\":";
  write_pose(os_, pose);
  if (cov.has_value()) {
    os_ << ",\"cov\":[";
    for (size_t i = 0; i < cov->size(); ++i) {
      if (i) os_ << ',';
      write_num(os_, (*cov)[i]);
    }
    os_ << ']';
  }
  if (rho.has_value()) {
    os_ << ",\"rho\":";
    write_num(os_, *rho);
  }
  end_event();
}

void TraceRecorder::pose3_estimated(int t, const Pose3& pose) {
  begin_event("pose3_estimated");
  os_ << ",\"t\":" << t << ",\"pose3\":";
  write_pose3(os_, pose);
  end_event();
}

void TraceRecorder::points_updated(int t, const std::vector<std::pair<int, Vec3>>& points) {
  begin_event("points_updated");
  os_ << ",\"t\":" << t << ",\"points3\":[";
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& [id, p] = points[i];
    os_ << (i ? "," : "") << "{\"id\":" << id << ",\"x\":";
    write_num(os_, p[0]);
    os_ << ",\"y\":";
    write_num(os_, p[1]);
    os_ << ",\"z\":";
    write_num(os_, p[2]);
    os_ << '}';
  }
  os_ << ']';
  end_event();
}

void TraceRecorder::belief_updated(int t, const std::vector<CellProb>& cells) {
  begin_event("belief_updated");
  os_ << ",\"t\":" << t << ",\"cells\":[";
  for (size_t i = 0; i < cells.size(); ++i) {
    if (i) os_ << ',';
    os_ << '[' << cells[i].row << ',' << cells[i].col << ',';
    write_num(os_, cells[i].p);
    os_ << ']';
  }
  os_ << ']';
  end_event();
}

void TraceRecorder::particles_updated(int t, const std::vector<Particle>& particles,
                                      const std::optional<std::vector<int>>& ancestors) {
  begin_event("particles_updated");
  os_ << ",\"t\":" << t << ",\"particles\":[";
  for (size_t i = 0; i < particles.size(); ++i) {
    const Particle& p = particles[i];
    if (i) os_ << ',';
    os_ << '[';
    write_num(os_, p.x);
    os_ << ',';
    write_num(os_, p.y);
    os_ << ',';
    write_num(os_, p.theta);
    os_ << ',';
    write_num(os_, p.w);
    os_ << ']';
  }
  os_ << ']';
  if (ancestors) {
    os_ << ",\"ancestors\":[";
    for (size_t i = 0; i < ancestors->size(); ++i) os_ << (i ? "," : "") << (*ancestors)[i];
    os_ << ']';
  }
  end_event();
}

void TraceRecorder::particle_maps_updated(
    int t, const std::vector<std::vector<LandmarkEstimate>>& maps) {
  begin_event("particle_maps_updated");
  os_ << ",\"t\":" << t << ",\"maps\":[";
  for (size_t i = 0; i < maps.size(); ++i) {
    os_ << (i ? ",[" : "[");
    for (size_t k = 0; k < maps[i].size(); ++k) {
      const LandmarkEstimate& lm = maps[i][k];
      os_ << (k ? ",[" : "[") << lm.id << ',';
      write_num(os_, lm.x);
      os_ << ',';
      write_num(os_, lm.y);
      os_ << ']';
    }
    os_ << ']';
  }
  os_ << ']';
  end_event();
}

void TraceRecorder::landmarks_updated(int t, const std::vector<LandmarkEstimate>& estimated) {
  begin_event("landmarks_updated");
  os_ << ",\"t\":" << t << ",\"estimated\":[";
  for (size_t i = 0; i < estimated.size(); ++i) {
    const LandmarkEstimate& e = estimated[i];
    if (i) os_ << ',';
    os_ << "{\"id\":" << e.id << ",\"x\":";
    write_num(os_, e.x);
    os_ << ",\"y\":";
    write_num(os_, e.y);
    if (e.has_sigma) {
      os_ << ",\"sx\":";
      write_num(os_, e.sx);
      os_ << ",\"sy\":";
      write_num(os_, e.sy);
    }
    os_ << '}';
  }
  os_ << ']';
  end_event();
}

void TraceRecorder::map_updated(int t, const std::vector<CellProb>& cells) {
  begin_event("map_updated");
  os_ << ",\"t\":" << t << ",\"cells\":[";
  for (size_t i = 0; i < cells.size(); ++i) {
    if (i) os_ << ',';
    os_ << '[' << cells[i].row << ',' << cells[i].col << ',';
    write_num(os_, cells[i].p);
    os_ << ']';
  }
  os_ << ']';
  end_event();
}

void TraceRecorder::constraint_added(int i, int j, const Twist& d,
                                    const std::optional<bool>& loop) {
  begin_event("constraint_added");
  os_ << ",\"i\":" << i << ",\"j\":" << j << ",\"d\":";
  write_twist(os_, d);
  if (loop.has_value()) {
    os_ << ",\"loop\":" << (*loop ? "true" : "false");
  }
  end_event();
}

void TraceRecorder::trajectory_found(const std::vector<Pose>& poses,
                                    const std::optional<std::vector<double>>& loop_weights) {
  begin_event("trajectory_found");
  os_ << ",\"poses\":[";
  for (size_t i = 0; i < poses.size(); ++i) {
    if (i) os_ << ',';
    write_pose(os_, poses[i]);
  }
  os_ << ']';
  if (loop_weights) {
    os_ << ",\"loop_weights\":[";
    for (size_t i = 0; i < loop_weights->size(); ++i) {
      if (i) os_ << ',';
      write_num(os_, (*loop_weights)[i]);
    }
    os_ << ']';
  }
  end_event();
}

void TraceRecorder::run_finished(const std::map<std::string, double>& metrics) {
  begin_event("run_finished");
  os_ << ",\"metrics\":{";
  bool first = true;
  for (const auto& [k, v] : metrics) {
    if (!first) os_ << ',';
    first = false;
    write_str(os_, k);
    os_ << ':';
    write_num(os_, v);
  }
  os_ << '}';
  end_event();
}

}  // namespace slam::core
