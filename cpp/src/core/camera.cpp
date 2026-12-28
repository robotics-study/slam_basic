#include "slam/core/camera.hpp"

#include <cmath>
#include <utility>

#include "slam/core/points.hpp"
#include "slam/core/se3.hpp"

namespace slam::core {

Pose3 camera_pose(const Pose3& body, const CameraConfig& camera) {
  return compose(compose(body, from_degrees(camera.mount)), kOptical);
}

Pixel project(const CameraConfig& camera, const Vec3& p) {
  return {camera.fx * p[0] / p[2] + camera.cx, camera.fy * p[1] / p[2] + camera.cy};
}

Vec3 back_project(const CameraConfig& camera, const Pixel& pixel) {
  return {(pixel.u - camera.cx) / camera.fx, (pixel.v - camera.cy) / camera.fy, 1.0};
}

Matrix projection_jacobian(const CameraConfig& camera, const Vec3& p) {
  return {{camera.fx / p[2], 0.0, -(camera.fx * p[0]) / (p[2] * p[2])},
          {0.0, camera.fy / p[2], -(camera.fy * p[1]) / (p[2] * p[2])}};
}

Matrix pose_jacobian(const CameraConfig& camera, const Vec3& p) {
  Matrix out;
  for (const Vector& j : projection_jacobian(camera, p)) out.push_back(pose_row(j, p));
  return out;
}

Vector pose_row(const Vector& j, const Vec3& p) {
  return {-j[0], -j[1], -j[2], j[1] * p[2] - j[2] * p[1], j[2] * p[0] - j[0] * p[2],
          j[0] * p[1] - j[1] * p[0]};
}

double disparity(const CameraConfig& camera, double depth) {
  return camera.fx * camera.baseline.value() / depth;
}

Descriptor flip_bits(Rng& rng, Descriptor bits, double p) {
  if (p <= 0.0) return bits;
  double log_keep = std::log(1.0 - p);
  // Kept in double until the range check: a gap can exceed every integer type.
  double k = -1.0;
  while (true) {
    k += 1.0 + std::floor(std::log(1.0 - rng.uniform01()) / log_keep);
    if (k >= static_cast<double>(kDescriptorBits)) return bits;
    unsigned bit = static_cast<unsigned>(k);
    bits[bit >> 5] ^= std::uint32_t{1} << (bit & 31U);
  }
}

CameraSimulator::CameraSimulator(const CameraConfig& config, const std::vector<Vec3>& points,
                                 const std::vector<Descriptor>& descriptors, Blocked blocked,
                                 long long seed)
    : config_(config),
      points_(points),
      descriptors_(descriptors),
      blocked_(std::move(blocked)),
      rng_(substream(seed, Stream::CAMERA)) {}

void CameraSimulator::observe(const Pose3& pose, Step& step) {
  step.camera_gt = pose;
  step.has_features = true;
  Vec3 right_eye = act(pose, {config_.baseline.value_or(0.0), 0.0, 0.0});
  for (size_t id = 0; id < points_.size(); ++id) observe_point(id, pose, right_eye, step);
  int n_false = rng_.poisson(config_.false_rate);
  for (int k = 0; k < n_false; ++k) {
    step.features.push_back(false_feature());
    step.feature_ids.push_back(-1);
  }
  // Without the shuffle the order of the list would reveal the ids.
  if (!config_.ids_given) rng_.shuffle(step.features, step.feature_ids);
}

bool CameraSimulator::in_image(double u, double v) const {
  return 0.0 <= u && u < config_.width && 0.0 <= v && v < config_.height;
}

Pixel CameraSimulator::random_pixel() {
  double u = static_cast<double>(config_.width) * rng_.uniform01();
  double v = static_cast<double>(config_.height) * rng_.uniform01();
  return {u, v};
}

void CameraSimulator::observe_point(size_t point_id, const Pose3& pose, const Vec3& right_eye,
                                    Step& step) {
  const Vec3& point = points_[point_id];
  Vec3 p = act_inverse(pose, point);
  if (!(config_.depth_min <= p[2] && p[2] <= config_.depth_max)) return;
  Pixel exact = project(config_, p);
  if (!in_image(exact.u, exact.v) || blocked_(pose.t, point)) return;
  if (!rng_.bernoulli(config_.p_detect)) return;
  bool outlier = rng_.bernoulli(config_.p_outlier);
  Pixel seen;
  if (outlier) {
    seen = random_pixel();
  } else {
    seen.u = exact.u + rng_.gaussian(0.0, config_.sigma_pixel);
    seen.v = exact.v + rng_.gaussian(0.0, config_.sigma_pixel);
    if (!in_image(seen.u, seen.v)) return;
  }
  Feature feature{seen.u, seen.v, {}, {}, {}};
  if (config_.baseline.has_value() && !outlier) {
    feature.u_right = observe_right(exact.u - disparity(config_, p[2]), exact.v, right_eye, point);
  }
  if (config_.descriptor_flip.has_value()) {
    feature.descriptor = flip_bits(rng_, descriptors_[point_id], *config_.descriptor_flip);
  }
  int id = static_cast<int>(point_id);
  if (config_.ids_given) feature.id = id;
  step.features.push_back(feature);
  step.feature_ids.push_back(outlier ? -1 : id);
}

// Column of the point in the right image, or nullopt when it is not seen there.
std::optional<double> CameraSimulator::observe_right(double u, double v, const Vec3& eye,
                                                     const Vec3& point) {
  if (!in_image(u, v) || blocked_(eye, point)) return std::nullopt;
  double seen = u + rng_.gaussian(0.0, config_.sigma_pixel);
  if (!in_image(seen, v)) return std::nullopt;
  return seen;
}

Feature CameraSimulator::false_feature() {
  Pixel p = random_pixel();
  Feature feature{p.u, p.v, {}, {}, {}};
  if (config_.descriptor_flip.has_value()) feature.descriptor = draw_descriptor(rng_);
  return feature;
}

}  // namespace slam::core
