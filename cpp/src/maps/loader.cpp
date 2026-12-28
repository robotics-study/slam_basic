#include "slam/maps/loader.hpp"

#include <cmath>
#include <filesystem>
#include <format>
#include <optional>
#include <stdexcept>

#include "slam/core/yaml.hpp"
#include "slam/maps/pgm.hpp"

namespace slam::maps {
namespace fs = std::filesystem;
using core::YamlNode;

namespace {

// Resolve a path referenced inside a yaml file relative to that file's directory.
std::string resolve(const std::string& base_file, const std::string& ref) {
  fs::path p(ref);
  if (p.is_absolute()) return fs::weakly_canonical(p).string();
  fs::path dir = fs::path(base_file).parent_path();
  return fs::weakly_canonical(dir / p).string();
}

// Accepted interval of a scenario number: [low, high], or (low, high] when open_low.
struct Bounds {
  double low = -INFINITY;
  double high = INFINITY;
  bool open_low = false;
};
constexpr Bounds kProbability{0.0, 1.0, false};
constexpr Bounds kNonNegative{0.0, INFINITY, false};
constexpr Bounds kPositive{0.0, INFINITY, true};

double number(const YamlNode& raw, const std::string& key, const Bounds& bounds,
              const std::optional<double>& fallback = {}) {
  double value = !raw.has(key) && fallback.has_value() ? *fallback : raw.at(key).as_double();
  bool above = bounds.open_low ? bounds.low < value : bounds.low <= value;
  if (!above || !(value <= bounds.high)) {
    throw std::runtime_error(std::format("'{}' must lie in {}{}, {}], got {}", key,
                                         bounds.open_low ? "(" : "[", bounds.low, bounds.high,
                                         value));
  }
  return value;
}

// A yaml pose [x, y, theta] with theta in degrees.
core::Pose place(const YamlNode& raw) {
  if (raw.seq.size() != 3) throw std::runtime_error("an alias pose is [x, y, theta_deg]");
  return core::Pose{raw.seq[0].as_double(), raw.seq[1].as_double(),
                    raw.seq[2].as_double() * (core::kPi / 180.0)};
}

core::LoopClosureConfig loop_closures(const YamlNode& raw) {
  core::LoopClosureConfig loops;
  loops.radius = number(raw, "radius", kPositive);
  loops.min_gap = static_cast<int>(number(raw, "min_gap", Bounds{1.0, INFINITY, false}));
  loops.sigma_xy = number(raw, "sigma_xy", kNonNegative);
  loops.sigma_theta = number(raw, "sigma_theta", kNonNegative);
  loops.p_detect = number(raw, "p_detect", kProbability, 1.0);
  loops.p_false = number(raw, "p_false", kProbability, 0.0);
  if (raw.has("aliases")) {
    for (const YamlNode& alias : raw.at("aliases").seq) {
      loops.aliases.push_back(core::PlaceAlias{place(alias.at("a")), place(alias.at("b")),
                                               number(alias, "radius", kPositive),
                                               number(alias, "p", kProbability, 1.0)});
    }
  }
  return loops;
}

template <size_t N>
std::array<double, N> numbers(const YamlNode& raw, const std::string& what) {
  if (raw.seq.size() != N) throw std::runtime_error(what);
  std::array<double, N> out;
  for (size_t k = 0; k < N; ++k) out[k] = raw.seq[k].as_double();
  return out;
}

core::Vec6 pose6(const YamlNode& raw, const std::string& what) {
  return numbers<6>(raw, what + " is [x, y, z, roll, pitch, yaw] in m and deg");
}

int whole(const YamlNode& raw, const std::string& key) {
  return static_cast<int>(number(raw, key, Bounds{1.0, INFINITY, false}));
}

// Like whole, but a fraction is an error.
int strictly_whole(const YamlNode& raw, const std::string& key,
                   std::optional<double> fallback = {}) {
  double value = number(raw, key, Bounds{1.0, INFINITY, false}, fallback);
  if (value != std::floor(value)) {
    throw std::runtime_error("'" + key + "' must be a whole number");
  }
  return static_cast<int>(value);
}

// The step interval of a sensor block; 1 when it declares none.
int every(const YamlNode& raw) { return strictly_whole(raw, "every", 1.0); }

core::SplineConfig spline_config(const YamlNode& raw) {
  core::SplineConfig spline;
  if (raw.has("control")) {
    for (const YamlNode& c : raw.at("control").seq) {
      spline.control.push_back(pose6(c, "a control point"));
    }
  }
  if (spline.control.size() < 4) {
    throw std::runtime_error("a spline needs at least 4 control points");
  }
  spline.knot = number(raw, "knot", kPositive);
  spline.tick = number(raw, "tick", kPositive);
  return spline;
}

core::ImuConfig imu_config(const YamlNode& raw) {
  core::ImuConfig imu;
  imu.per_tick = strictly_whole(raw, "per_tick");
  imu.sigma_gyro = number(raw, "sigma_gyro", kNonNegative);
  imu.sigma_accel = number(raw, "sigma_accel", kNonNegative);
  imu.sigma_gyro_walk = number(raw, "sigma_gyro_walk", kNonNegative);
  imu.sigma_accel_walk = number(raw, "sigma_accel_walk", kNonNegative);
  if (raw.has("gyro_bias")) {
    imu.gyro_bias = numbers<3>(raw.at("gyro_bias"), "imu.gyro_bias is [x, y, z]");
  }
  if (raw.has("accel_bias")) {
    imu.accel_bias = numbers<3>(raw.at("accel_bias"), "imu.accel_bias is [x, y, z]");
  }
  imu.gravity = number(raw, "gravity", kNonNegative, 9.81);
  return imu;
}

core::Box3 box3(const YamlNode& raw) {
  core::Box3 box{numbers<3>(raw.at("min"), "a box min is [x, y, z]"),
                 numbers<3>(raw.at("max"), "a box max is [x, y, z]")};
  for (size_t k = 0; k < 3; ++k) {
    if (box.low[k] >= box.high[k]) throw std::runtime_error("a box of the world needs min < max");
  }
  return box;
}

core::Plane plane(const YamlNode& raw) {
  core::Plane out{numbers<3>(raw.at("normal"), "a plane normal is [x, y, z]"),
                  number(raw, "offset", Bounds{})};
  if (out.normal == core::Vec3{}) throw std::runtime_error("a plane normal must not be zero");
  return out;
}

core::Pole pole(const YamlNode& raw) {
  double z_min = number(raw, "z_min", Bounds{});
  return {number(raw, "x", Bounds{}), number(raw, "y", Bounds{}), number(raw, "radius", kPositive),
          z_min, number(raw, "z_max", Bounds{z_min, INFINITY, true})};
}

core::WorldConfig world_config(const YamlNode& raw) {
  core::WorldConfig world;
  if (raw.has("planes")) {
    for (const YamlNode& p : raw.at("planes").seq) world.planes.push_back(plane(p));
  }
  if (raw.has("boxes")) {
    for (const YamlNode& b : raw.at("boxes").seq) world.boxes.push_back(box3(b));
  }
  if (raw.has("poles")) {
    for (const YamlNode& p : raw.at("poles").seq) world.poles.push_back(pole(p));
  }
  if (world.planes.empty() && world.boxes.empty() && world.poles.empty()) {
    throw std::runtime_error("world needs at least one of planes, boxes, poles");
  }
  return world;
}

core::LidarConfig lidar_config(const YamlNode& raw) {
  const std::string elevation = "lidar.elevation_deg is [low, high] within [-90, 90]";
  core::LidarConfig lidar;
  lidar.elevation_deg = numbers<2>(raw.at("elevation_deg"), elevation);
  auto [low, high] = lidar.elevation_deg;
  if (!(-90.0 <= low && low <= high && high <= 90.0)) throw std::runtime_error(elevation);
  lidar.rings = strictly_whole(raw, "rings");
  lidar.columns = strictly_whole(raw, "columns");
  lidar.range_min = number(raw, "range_min", kNonNegative);
  lidar.range_max = number(raw, "range_max", Bounds{lidar.range_min, INFINITY, true});
  lidar.sigma_range = number(raw, "sigma_range", kNonNegative);
  lidar.resolution = number(raw, "resolution", kPositive);
  if (raw.has("mount")) lidar.mount = pose6(raw.at("mount"), "lidar.mount");
  lidar.every = every(raw);
  return lidar;
}

core::PointsConfig points_config(const YamlNode& raw) {
  core::PointsConfig points;
  if (raw.has("list")) {
    for (const YamlNode& p : raw.at("list").seq) {
      points.listed.push_back(numbers<3>(p, "a point is [x, y, z]"));
    }
  }
  if (raw.has("walls")) {
    const YamlNode& w = raw.at("walls");
    double z_min = number(w, "z_min", Bounds{});
    points.walls = core::WallPoints{whole(w, "count"), z_min,
                                    number(w, "z_max", Bounds{z_min, INFINITY, false})};
  }
  if (raw.has("box")) {
    const YamlNode& b = raw.at("box");
    core::BoxPoints box{whole(b, "count"), numbers<3>(b.at("min"), "box.min is [x, y, z]"),
                        numbers<3>(b.at("max"), "box.max is [x, y, z]")};
    for (size_t k = 0; k < 3; ++k) {
      if (box.low[k] > box.high[k]) throw std::runtime_error("box.min exceeds box.max");
    }
    points.box = box;
  }
  if (points.listed.empty() && !points.walls && !points.box) {
    throw std::runtime_error("points needs at least one of list, walls, box");
  }
  return points;
}

core::CameraConfig camera_config(const YamlNode& raw) {
  std::string ids = raw.has("ids") ? raw.at("ids").as_string() : "given";
  if (ids != "given" && ids != "hidden") {
    throw std::runtime_error("camera.ids must be given|hidden, got '" + ids + "'");
  }
  core::CameraConfig c;
  c.width = whole(raw, "width");
  c.height = whole(raw, "height");
  c.fx = number(raw, "fx", kPositive);
  c.fy = number(raw, "fy", kPositive);
  c.cx = number(raw, "cx", Bounds{});
  c.cy = number(raw, "cy", Bounds{});
  c.depth_min = number(raw, "depth_min", kPositive);
  c.depth_max = number(raw, "depth_max", Bounds{c.depth_min, INFINITY, false});
  c.sigma_pixel = number(raw, "sigma_pixel", kNonNegative);
  if (raw.has("mount")) c.mount = pose6(raw.at("mount"), "camera.mount");
  c.p_detect = number(raw, "p_detect", kProbability, 1.0);
  c.p_outlier = number(raw, "p_outlier", kProbability, 0.0);
  c.false_rate = number(raw, "false_rate", kNonNegative, 0.0);
  c.ids_given = ids == "given";
  if (raw.has("baseline")) c.baseline = number(raw, "baseline", kPositive);
  if (raw.has("descriptor_flip")) {
    c.descriptor_flip = number(raw, "descriptor_flip", Bounds{0.0, 0.5, false});
  }
  c.every = every(raw);
  return c;
}

// Reject a setting the sensor type would silently ignore.
void check_sensor_keys(const std::string& stype, const YamlNode& sensor_raw) {
  auto reject = [&](const std::string& key) {
    if (sensor_raw.has(key)) {
      throw std::runtime_error("sensor." + key + " does not apply to sensor type '" + stype + "'");
    }
  };
  if (stype != "landmarks" && stype != "detections") reject("p_detect");
  if (stype != "detections") reject("false_rate");
}

}  // namespace

OccupancyGrid2D load_map(const std::string& path) {
  YamlNode root = core::parse_yaml_file(path);
  std::string type = root.at("type").as_string();
  if (type != "occupancy_grid") {
    throw std::runtime_error("unsupported map type '" + type + "' (only occupancy_grid)");
  }
  std::string image_path = resolve(path, root.at("image").as_string());
  PgmImage img = load_pgm(image_path);
  const YamlNode& origin = root.at("origin");
  std::array<double, 2> origin_xy{origin.seq.at(0).as_double(), origin.seq.at(1).as_double()};
  double free_thresh = root.has("free_thresh") ? root.at("free_thresh").as_double() : 0.65;
  return OccupancyGrid2D(std::move(img.pixels), img.height, img.width,
                         root.at("resolution").as_double(), origin_xy, free_thresh);
}

Scenario load_scenario(const std::string& path) {
  YamlNode root = core::parse_yaml_file(path);
  // Required keys throw through at() when missing (map, path + step_meters, poses3 or spline,
  // sensor, odom_noise, seed — the Python loader raises on exactly these too).
  Scenario sc;
  sc.map_path = resolve(path, root.at("map").as_string());
  sc.grid = load_map(sc.map_path);
  bool timed = root.has("poses3") || root.has("spline");
  if (timed && (root.has("path") || root.has("step_meters") ||
                (root.has("poses3") && root.has("spline")))) {
    throw std::runtime_error("scenario " + path +
                             ": only one of path + step_meters, poses3, spline may be given");
  }
  if (root.has("imu") && !root.has("spline")) {
    throw std::runtime_error("scenario " + path + ": an imu needs a spline");
  }
  if (root.has("lidar") && !(root.has("spline") && root.has("world"))) {
    throw std::runtime_error("scenario " + path + ": a lidar needs a spline and a world");
  }
  if (root.has("world")) sc.world = world_config(root.at("world"));
  if (root.has("lidar")) sc.lidar = lidar_config(root.at("lidar"));
  if (root.has("spline")) {
    sc.spline = spline_config(root.at("spline"));
    for (const core::Vec6& c : sc.spline->control) sc.waypoints.emplace_back(c[0], c[1]);
    sc.step_meters = INFINITY;
    if (root.has("imu")) sc.imu = imu_config(root.at("imu"));
  } else if (root.has("poses3")) {
    sc.has_poses3 = true;
    for (const YamlNode& p : root.at("poses3").seq) {
      sc.poses3.push_back(pose6(p, "an entry of poses3"));
      sc.waypoints.emplace_back(sc.poses3.back()[0], sc.poses3.back()[1]);
    }
    sc.step_meters = INFINITY;
  } else {
    for (const YamlNode& p : root.at("path").seq) {
      sc.waypoints.emplace_back(p.seq.at(0).as_double(), p.seq.at(1).as_double());
    }
    sc.step_meters = root.at("step_meters").as_double();
  }

  const YamlNode& sensor_raw = root.at("sensor");
  std::string stype = sensor_raw.at("type").as_string();
  if (stype != "beam" && stype != "landmarks" && stype != "detections") {
    throw std::runtime_error("scenario " + path +
                             " sensor.type must be beam|landmarks|detections, got '" + stype +
                             "'");
  }
  check_sensor_keys(stype, sensor_raw);
  sc.sensor.type = stype;
  sc.sensor.range_max = sensor_raw.at("range_max").as_double();
  sc.sensor.sigma_range = sensor_raw.at("sigma_range").as_double();
  if (sensor_raw.has("beams")) {
    sc.sensor.has_beams = true;
    sc.sensor.beams = static_cast<int>(sensor_raw.at("beams").as_int());
  }
  if (sensor_raw.has("fov_deg")) {
    sc.sensor.has_fov_deg = true;
    sc.sensor.fov_deg = sensor_raw.at("fov_deg").as_double();
  }
  if (sensor_raw.has("sigma_bearing")) {
    sc.sensor.has_sigma_bearing = true;
    sc.sensor.sigma_bearing = sensor_raw.at("sigma_bearing").as_double();
  }
  if (sensor_raw.has("p_detect")) {
    sc.sensor.has_p_detect = true;
    sc.sensor.p_detect = number(sensor_raw, "p_detect", kProbability);
  }
  if (sensor_raw.has("false_rate")) {
    sc.sensor.has_false_rate = true;
    sc.sensor.false_rate = number(sensor_raw, "false_rate", kNonNegative);
  }
  sc.sensor.every = every(sensor_raw);
  // Optional on EITHER sensor type: a beam scenario may declare GT landmark points
  // too (the features section scores against them — the algorithm never reads them).
  if (root.has("landmarks")) {
    sc.has_landmarks = true;
    for (const YamlNode& p : root.at("landmarks").seq) {
      sc.landmarks.emplace_back(p.seq.at(0).as_double(), p.seq.at(1).as_double());
    }
  }
  if (stype == "detections" && (!sc.has_landmarks || !sc.sensor.has_sigma_bearing)) {
    throw std::runtime_error("scenario " + path +
                             ": detections need landmarks and sensor.sigma_bearing");
  }
  if (root.has("loop_closures")) {
    sc.has_loops = true;
    sc.loops = loop_closures(root.at("loop_closures"));
  }
  if (root.has("points")) {
    sc.has_points = true;
    sc.points = points_config(root.at("points"));
  }
  if (root.has("camera")) {
    if (!sc.has_points) throw std::runtime_error("scenario " + path + ": a camera needs points");
    sc.has_camera = true;
    sc.camera = camera_config(root.at("camera"));
  }
  const YamlNode& odom_noise = root.at("odom_noise");
  sc.sigma_xy = odom_noise.at("sigma_xy").as_double();
  sc.sigma_theta = odom_noise.at("sigma_theta").as_double();
  sc.seed = static_cast<long long>(root.at("seed").as_int());
  return sc;
}

}  // namespace slam::maps
