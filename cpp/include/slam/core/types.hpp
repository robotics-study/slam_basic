#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace slam::core {

// The double nearest to pi — bit-identical to Python's math.pi (both are the same
// IEEE-754 rounding of pi); every geometry formula uses this exact constant.
inline constexpr double kPi = 3.14159265358979323846264338327950288;

// Grid index (row, col), ints; row 0 = top image row. Owned by the map layer.
struct Cell {
  int row = 0;
  int col = 0;
  bool operator==(const Cell& o) const { return row == o.row && col == o.col; }
};

// World point (x, y), meters. Scan endpoints live in the ROBOT frame; every other
// point in this codebase is world-frame. Exact equality is a real predicate here:
// every float decision upstream is bit-identical across languages.
struct Point {
  double x = 0.0;
  double y = 0.0;
  bool operator==(const Point& o) const { return x == o.x && y == o.y; }
};

// 3D point or vector (x, y, z) in meters (or radians for a rotation vector).
using Vec3 = std::array<double, 3>;
// 3x3 rotation matrix, row-major.
using Rotation = std::array<double, 9>;
// Pose as written in yaml: [x, y, z, roll, pitch, yaw], meters and DEGREES.
using Vec6 = std::array<double, 6>;
// Binary descriptor: 8 words of 32 bits; bit k is bit k & 31 of word k >> 5.
inline constexpr int kDescriptorBits = 256;
using Descriptor = std::array<std::uint32_t, kDescriptorBits / 32>;

// Rigid motion T_ab in 3D: x_a = r x_b + t. Operations live in core/se3.hpp.
struct Pose3 {
  Rotation r{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3 t{0.0, 0.0, 0.0};
};

// World pose (x, y meters, theta radians in [-pi, pi) after wrap).
struct Pose {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

// Robot-frame motion command: displacement (dx, dy) meters + rotation dtheta rad.
// A Step's twist is the EXACT inverse composition gt_{t-1} (+)⁻¹ gt_t plus drawn
// noise — algorithms read `odom`, never ground truth.
struct Twist {
  double dx = 0.0;
  double dy = 0.0;
  double dtheta = 0.0;
};

// One landmark observation: id = scenario list order, bearing relative to the robot
// heading (rad), range in meters. Association is GIVEN (as in the FastSLAM papers).
struct LandmarkObs {
  int id = 0;
  double bearing = 0.0;
  double range = 0.0;
};

// One landmark detection of UNKNOWN correspondence: bearing relative to the robot heading
// (rad) and range (m). It may be a false detection; the truth is kept apart in
// Step::detection_ids.
struct Detection {
  double bearing = 0.0;
  double range = 0.0;
};

// A loop closure constraint between the past step `i` and the step that carries it: `d`
// is the measured pose of the current step in the frame of step `i`.
struct LoopClosure {
  int i = 0;
  Twist d;
};

// One image feature at pixel (u, v). `id` is the point the front end matched it to (empty:
// unmatched, or the scenario hides ids); the match may be wrong. `u_right` is the column in
// the right image of a stereo pair (empty: not seen there). The truth is kept apart in
// Step::feature_ids.
struct Feature {
  double u = 0.0;
  double v = 0.0;
  std::optional<int> id;
  std::optional<double> u_right;
  std::optional<Descriptor> descriptor;
};

// One reading of the inertial measurement unit at time `stamp` (s): angular rate (rad/s) and
// specific force (m/s^2), both in body axes.
struct ImuSample {
  double stamp = 0.0;
  Vec3 gyro{};
  Vec3 accel{};
};

// What an inertial estimator has to find besides the pose, at the stamp of its step: the body
// velocity in world axes and the two sensor biases.
struct ImuTruth {
  Vec3 velocity{};
  Vec3 gyro_bias{};
  Vec3 accel_bias{};
};

// An estimator's current belief about landmark `id` (world position + optional
// per-axis standard deviations, emitted on landmarks_updated events).
struct LandmarkEstimate {
  int id = 0;
  double x = 0.0;
  double y = 0.0;
  bool has_sigma = false;
  double sx = 0.0;
  double sy = 0.0;
};

// One cell of a belief/map update payload ([row, col, value]): p is the occupancy
// probability on belief_updated and the log-odds on map_updated (Python mirrors
// both with plain (int, int, float) tuples).
struct CellProb {
  int row = 0;
  int col = 0;
  double p = 0.0;
};

// One particle of a particles_updated payload: pose + normalized weight (uniform
// right after resampling).
struct Particle {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  double w = 0.0;
};

// One simulator step t. `gt` is ground truth (visualization + metrics ONLY);
// `has_odom/odom` is the noisy robot-frame command that ARRIVED at t (absent on
// step 0 — no move arrived there); exactly one of scan / obs / detections carries the
// reading, except in the steps a sensor with `every` > 1 skips. `loops` is set iff the scenario declares loop closures. `detection_ids` and
// `loop_inliers` are ground truth like `gt`: the landmark id of each detection (-1 =
// false detection) and whether each loop closure is correct. With a camera, `features`
// holds the image features; `feature_ids` (the point each one really shows, -1 = none) and
// `camera_gt` (T_world_camera) are ground truth. `gt3` is the true SE(3) body pose, set only
// when the scenario lists `poses3` or a `spline`; otherwise the body pose is `gt` lifted to
// z = 0. A spline scenario has time: `stamp` is that of the step in seconds. `imu` (set iff
// `imu_gt` is) holds the samples taken after the previous step up to and including `stamp`;
// `imu_gt` is ground truth. `cloud` is a LiDAR scan as a range image, one integer per ray in
// firing order (0 = no return), whose sweep ended at `stamp`; core/lidar turns it into points.
struct Step {
  int t = 0;
  Pose gt;
  bool has_odom = false;
  Twist odom;
  bool has_scan = false;
  std::vector<Point> scan;
  bool has_obs = false;
  std::vector<LandmarkObs> obs;
  bool has_detections = false;
  std::vector<Detection> detections;
  std::vector<int> detection_ids;
  bool has_loops = false;
  std::vector<LoopClosure> loops;
  std::vector<bool> loop_inliers;
  std::optional<Pose3> gt3;
  bool has_features = false;
  Pose3 camera_gt;
  std::vector<Feature> features;
  std::vector<int> feature_ids;
  std::optional<double> stamp;
  std::vector<ImuSample> imu;
  std::optional<ImuTruth> imu_gt;
  std::optional<std::vector<int>> cloud;
};

// Parsed `sensor:` block of a scenario yaml (see spec/data_formats.md). The `type`
// string equals the Capability value an estimator must declare.
struct SensorConfig {
  std::string type;  // "beam" | "landmarks" | "detections"
  double range_max = 0.0;
  double sigma_range = 0.0;
  bool has_beams = false;
  int beams = 0;
  bool has_fov_deg = false;
  double fov_deg = 0.0;
  bool has_sigma_bearing = false;
  double sigma_bearing = 0.0;
  bool has_p_detect = false;
  double p_detect = 1.0;  // probability that a visible landmark is observed
  bool has_false_rate = false;
  double false_rate = 0.0;  // mean number of false detections per step
  int every = 1;            // measures in the steps t with t mod every == 0
};

// Two places that look the same: the surroundings of pose `b` are indistinguishable from
// those of pose `a`, within `radius` meters of either; `p` is the probability that such a
// visit yields a (wrong) loop closure.
struct PlaceAlias {
  Pose a;
  Pose b;
  double radius = 0.0;
  double p = 1.0;
};

// Parsed `loop_closures:` block of a scenario yaml (see spec/data_formats.md).
struct LoopClosureConfig {
  double radius = 0.0;
  int min_gap = 1;
  double sigma_xy = 0.0;
  double sigma_theta = 0.0;
  double p_detect = 1.0;
  double p_false = 0.0;
  std::vector<PlaceAlias> aliases;
};

// `count` random points on the walls, at heights in [z_min, z_max].
struct WallPoints {
  int count = 0;
  double z_min = 0.0;
  double z_max = 0.0;
};

// `count` random points in the axis-aligned box [low, high].
struct BoxPoints {
  int count = 0;
  Vec3 low{};
  Vec3 high{};
};

// Parsed `points:` block: listed points, then wall points, then box points.
struct PointsConfig {
  std::vector<Vec3> listed;
  std::optional<WallPoints> walls;
  std::optional<BoxPoints> box;
};

// Parsed `camera:` block (see spec/data_formats.md). Pixels for the image and the
// intrinsics, meters for depth and baseline; `mount` is the camera in the body frame.
struct CameraConfig {
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double depth_min = 0.0;
  double depth_max = 0.0;
  double sigma_pixel = 0.0;
  Vec6 mount{};
  double p_detect = 1.0;
  double p_outlier = 0.0;
  double false_rate = 0.0;
  bool ids_given = true;
  std::optional<double> baseline;         // empty = one camera
  std::optional<double> descriptor_flip;  // empty = no descriptors
  int every = 1;                          // takes a frame in the steps t with t mod every == 0
};

// Parsed `spline:` block: a uniform cubic B-spline over [x, y, z, roll, pitch, yaw]. `tick` is
// the time between steps and `knot` the time between control points, in seconds.
struct SplineConfig {
  double tick = 0.0;
  double knot = 0.0;
  std::vector<Vec6> control;
};

// Parsed `imu:` block (see spec/data_formats.md). The noise densities are those of continuous
// time, so they do not depend on the sampling rate. The biases are those of the first sample.
struct ImuConfig {
  int per_tick = 1;
  double sigma_gyro = 0.0;        // rad/s/sqrt(Hz)
  double sigma_accel = 0.0;       // m/s^2/sqrt(Hz)
  double sigma_gyro_walk = 0.0;   // rad/s^2/sqrt(Hz)
  double sigma_accel_walk = 0.0;  // m/s^3/sqrt(Hz)
  Vec3 gyro_bias{};
  Vec3 accel_bias{};
  double gravity = 9.81;
};

// The infinite plane of the points p with normal . p = offset.
struct Plane {
  Vec3 normal{};
  double offset = 0.0;
};

// The solid axis-aligned box [low, high].
struct Box3 {
  Vec3 low{};
  Vec3 high{};
};

// The side of a vertical cylinder between two heights.
struct Pole {
  double x = 0.0;
  double y = 0.0;
  double radius = 0.0;
  double z_min = 0.0;
  double z_max = 0.0;
};

// Parsed `world:` block: the surfaces of the 3D world.
struct WorldConfig {
  std::vector<Plane> planes;
  std::vector<Box3> boxes;
  std::vector<Pole> poles;
};

// Parsed `lidar:` block (see spec/data_formats.md). `elevation_deg` holds the angles of the
// first and the last ring, `mount` is the LiDAR in the body frame, and one turn takes `every`
// steps. Ranges are reported in multiples of `resolution`.
struct LidarConfig {
  int rings = 1;
  int columns = 1;
  std::array<double, 2> elevation_deg{};
  double range_min = 0.0;
  double range_max = 0.0;
  double sigma_range = 0.0;
  double resolution = 0.0;
  Vec6 mount{};
  int every = 1;
};

// A log-odds occupancy map (the mapping section's output): one float per cell on the
// SAME raster geometry as the ground-truth grid it is scored against. A cell counts
// occupied iff log_odds > 0 (unknown stays at its prior, never "occupied").
struct LogOddsGrid {
  double resolution = 0.0;
  std::array<double, 2> origin{0.0, 0.0};
  int height = 0;
  int width = 0;
  std::vector<double> log_odds;  // row-major [height][width]

  double at(int row, int col) const { return log_odds[static_cast<size_t>(row) * width + col]; }
};

// Inputs an estimator can consume. The primary sensors match the scenario's `sensor.type`;
// the others are extra inputs a scenario may carry on top of it.
enum class Capability {
  BEAM,
  LANDMARKS,
  DETECTIONS,
  LOOP_CLOSURES,       // loop closure constraints
  IMU,                 // angular rate and specific force samples
  LIDAR,               // range images of a spinning multi-ring LiDAR
  CAMERA,              // image features (u, v)
  CAMERA_IDS,          // ... matched to point ids
  CAMERA_STEREO,       // ... with the column in a right image
  CAMERA_DESCRIPTORS,  // ... with binary descriptors
};

inline bool is_primary_sensor(Capability c) {
  return c == Capability::BEAM || c == Capability::LANDMARKS || c == Capability::DETECTIONS;
}

inline const char* to_string(Capability c) {
  switch (c) {
    case Capability::BEAM: return "beam";
    case Capability::LANDMARKS: return "landmarks";
    case Capability::DETECTIONS: return "detections";
    case Capability::LOOP_CLOSURES: return "loop_closures";
    case Capability::IMU: return "imu";
    case Capability::LIDAR: return "lidar";
    case Capability::CAMERA: return "camera";
    case Capability::CAMERA_IDS: return "camera_ids";
    case Capability::CAMERA_STEREO: return "camera_stereo";
    case Capability::CAMERA_DESCRIPTORS: return "camera_descriptors";
  }
  throw std::logic_error("unhandled capability");
}
inline Capability capability_from(const std::string& s) {
  if (s == "beam") return Capability::BEAM;
  if (s == "landmarks") return Capability::LANDMARKS;
  if (s == "detections") return Capability::DETECTIONS;
  if (s == "loop_closures") return Capability::LOOP_CLOSURES;
  if (s == "imu") return Capability::IMU;
  if (s == "lidar") return Capability::LIDAR;
  if (s == "camera") return Capability::CAMERA;
  if (s == "camera_ids") return Capability::CAMERA_IDS;
  if (s == "camera_stereo") return Capability::CAMERA_STEREO;
  if (s == "camera_descriptors") return Capability::CAMERA_DESCRIPTORS;
  throw std::runtime_error("unknown capability '" + s + "'");
}

// Read-only grid view the simulator raycasts against and metrics score against.
// Algorithms depend on THIS (via Episode.grid), never on a concrete map class;
// maps/OccupancyGrid2D is the one implementation. Coordinate-frame conversion is
// owned by the map layer (fixed formulas mirrored 1:1 from Python).
struct ScanGrid {
  virtual ~ScanGrid() = default;
  virtual int width() const = 0;
  virtual int height() const = 0;
  virtual double resolution() const = 0;
  virtual std::array<double, 2> origin() const = 0;
  virtual bool in_bounds(int row, int col) const = 0;
  // Out of bounds counts as NOT occupied (a ray leaving the map misses; the
  // scenario guarantees the robot itself never leaves free space).
  virtual bool occupied(int row, int col) const = 0;
  virtual Point cell_to_world(int row, int col) const = 0;
  virtual Cell world_to_cell(double x, double y) const = 0;
};

// Body pose, velocity (world axes) and angular rate (body axes) at step 0, which estimators may
// assume known.
struct StartState {
  Pose3 pose;
  Vec3 velocity{};
  Vec3 angular_rate{};
};

// Everything one estimator run consumes: the step stream (ground truth + noisy
// odometry + observations, drawn in contract order from the scenario seed), the
// ground-truth landmark points (id = list order; optional on either sensor type), and the
// ground-truth grid. `points` are the true 3D points (index = id) and `descriptors` their
// error-free descriptors (empty when the camera has none). The grid, the landmarks and the
// points are the map an algorithm that localizes in a known map receives, ground truth for
// all others. `start` (spline scenarios) and `body_camera` (T_body_camera, camera scenarios)
// are known to algorithms: the assumed start state and a calibration. So are `tick`, the time
// between the steps of a spline scenario, and `lidar`, the data sheet of the LiDAR.
struct Episode {
  std::vector<Step> steps;
  bool has_landmarks = false;
  std::vector<Point> landmarks;
  const ScanGrid* grid = nullptr;
  bool has_points = false;
  std::vector<Vec3> points;
  std::vector<Descriptor> descriptors;
  std::optional<StartState> start;
  std::optional<Pose3> body_camera;
  std::optional<double> tick;
  std::optional<LidarConfig> lidar;
};

// What an estimator returns: per-step estimated poses (index == step t) plus the
// branch-specific estimates (landmark list / log-odds map); unset ones skip the
// matching metric in core/metrics.
struct EstimateResult {
  std::vector<Pose> poses;
  bool has_landmarks = false;
  std::vector<LandmarkEstimate> landmarks;
  bool has_grid = false;
  LogOddsGrid grid;
};

}  // namespace slam::core
