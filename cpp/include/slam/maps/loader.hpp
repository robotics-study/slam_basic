#pragma once

#include <optional>
#include <string>
#include <vector>

#include "slam/core/types.hpp"
#include "slam/maps/occupancy_grid.hpp"

namespace slam::maps {

// One parsed scenario yaml: the map, the GT polyline (world coords), the arc
// spacing, the sensor block, landmark points (id = list order; optional on EITHER
// sensor type — a beam scenario may declare GT points for scoring), the odometry
// noise sigmas and the splitmix64 seed. The loader parses; core/sim
// builds the Step stream from it (the loader never touches rng). Dispatch is on
// the yaml `type` field, not the extension.
struct Scenario {
  std::string map_path;  // absolute, resolved relative to the scenario file
  OccupancyGrid2D grid;
  std::vector<core::Point> waypoints;
  double step_meters = 0.0;
  core::SensorConfig sensor;
  bool has_landmarks = false;
  std::vector<core::Point> landmarks;
  double sigma_xy = 0.0;
  double sigma_theta = 0.0;
  long long seed = 0;
  bool has_loops = false;  // optional simulated loop closure front end
  core::LoopClosureConfig loops;
  bool has_camera = false;  // optional pinhole camera observing the 3D points
  core::CameraConfig camera;
  bool has_points = false;
  core::PointsConfig points;
  // One SE(3) body pose per step instead of a path. `waypoints` then holds their (x, y) and
  // `step_meters` is infinite, since nothing is resampled.
  bool has_poses3 = false;
  std::vector<core::Vec6> poses3;
  // The third way to declare the motion. `waypoints` then holds the (x, y) of the control
  // points and `step_meters` is infinite. An imu needs it.
  std::optional<core::SplineConfig> spline;
  std::optional<core::ImuConfig> imu;
  std::optional<core::WorldConfig> world;
  std::optional<core::LidarConfig> lidar;  // needs the spline and the world
};

// Dispatches on the yaml `type` field. Only occupancy_grid is implemented; other
// types throw a clear error.
OccupancyGrid2D load_map(const std::string& path);

Scenario load_scenario(const std::string& path);

}  // namespace slam::maps
