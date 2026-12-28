#include "slam/filter_based/fastslam_1.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "slam/core/geometry.hpp"
#include "slam/core/libm.hpp"

// Bit-identical mirror of the Python module: every multiply, add and divide rounds where
// the Python line rounds (-ffp-contract=off), and sin/cos go through core/libm.hpp.

namespace slam::filter_based {

using slam::core::Detection;
using slam::core::EstimateResult;
using slam::core::kPi;
using slam::core::LandmarkEstimate;
using slam::core::LandmarkObs;
using slam::core::Particle;
using slam::core::Point;
using slam::core::Pose;
using slam::core::Step;
using slam::core::TraceRecorder;
using slam::core::Twist;
using slam::core::wrap;

namespace {

using NodePtr = std::shared_ptr<const LandmarkTree::Node>;

NodePtr branch(NodePtr left, NodePtr right) {
  return std::make_shared<const LandmarkTree::Node>(
      LandmarkTree::Node{std::move(left), std::move(right), {}});
}

NodePtr with_leaf(const NodePtr& node, int level, int slot, const LandmarkGaussian& leaf) {
  if (level == 0) {
    return std::make_shared<const LandmarkTree::Node>(LandmarkTree::Node{nullptr, nullptr, leaf});
  }
  const NodePtr left = node ? node->left : nullptr;
  const NodePtr right = node ? node->right : nullptr;
  if ((slot >> (level - 1)) & 1) return branch(left, with_leaf(right, level - 1, slot, leaf));
  return branch(with_leaf(left, level - 1, slot, leaf), right);
}

}  // namespace

const LandmarkGaussian& LandmarkTree::get(int slot) const {
  assert(slot >= 0 && slot < size_);
  const Node* node = root_.get();
  for (int level = depth_ - 1; level >= 0; --level) {
    node = ((slot >> level) & 1) ? node->right.get() : node->left.get();
  }
  return node->leaf;
}

LandmarkTree LandmarkTree::replaced(int slot, const LandmarkGaussian& leaf) const {
  LandmarkTree out = *this;
  out.root_ = with_leaf(root_, depth_, slot, leaf);
  return out;
}

LandmarkTree LandmarkTree::appended(const LandmarkGaussian& leaf) const {
  LandmarkTree out = *this;
  if (size_ == 1 << depth_) {  // full: the old tree becomes the left half
    out.root_ = branch(root_, nullptr);
    out.depth_ = depth_ + 1;
  }
  out.root_ = with_leaf(out.root_, out.depth_, size_, leaf);
  out.size_ = size_ + 1;
  return out;
}

FastSlam1::FastSlam1(slam::core::ParamSet params)
    : slam::core::Estimator(std::move(params)),
      m_(static_cast<int>(params_.get_int("n_particles"))),
      threshold_(params_.get_float("resample_threshold")),
      sigma_xy_(params_.get_float("sigma_xy")),
      sigma_theta_(params_.get_float("sigma_theta")),
      r_range_(params_.get_float("sigma_range") * params_.get_float("sigma_range")),
      r_bearing_(params_.get_float("sigma_bearing") * params_.get_float("sigma_bearing")),
      log_new_(std::log(2.0 * kPi * params_.get_float("new_landmark_likelihood"))),
      rng_(params_.get_int("seed")),
      inv_m_(1.0 / static_cast<double>(m_)) {
  const Pose start{params_.get_float("x0"), params_.get_float("y0"),
                   params_.get_float("theta_deg") * (kPi / 180.0)};  // math.radians
  particles_.assign(static_cast<size_t>(m_), start);
  w_.assign(static_cast<size_t>(m_), inv_m_);
  maps_.resize(static_cast<size_t>(m_));
}

void FastSlam1::move(const Twist& u) {
  for (Pose& p : particles_) {
    const double ex = rng_.gaussian(0.0, sigma_xy_);
    const double ey = rng_.gaussian(0.0, sigma_xy_);
    const double et = rng_.gaussian(0.0, sigma_theta_);
    p = slam::core::pose_compose(p, Twist{u.dx + ex, u.dy + ey, u.dtheta + et});
  }
}

LandmarkGaussian FastSlam1::initial(const Pose& pose, const Detection& z) const {
  // Back-projection. In the world frame B⁻¹RB⁻ᵀ has the variance σ_r² along the line of
  // sight and r²σ_b² across it.
  const Point at = slam::core::robot_to_world(
      Point{z.range * slam::core::libm_cos(z.bearing), z.range * slam::core::libm_sin(z.bearing)},
      pose);
  const double phi = pose.theta + z.bearing;
  const double c = slam::core::libm_cos(phi);
  const double s = slam::core::libm_sin(phi);
  const double across = (z.range * z.range) * r_bearing_;
  return {at.x, at.y, r_range_ * (c * c) + across * (s * s), (r_range_ - across) * (c * s),
          r_range_ * (s * s) + across * (c * c)};
}

std::pair<LandmarkGaussian, double> FastSlam1::corrected(const Pose& pose,
                                                         const LandmarkGaussian& lm,
                                                         const Detection& z) const {
  const double dx = lm.x - pose.x;
  const double dy = lm.y - pose.y;
  const double r = std::sqrt(dx * dx + dy * dy);
  // B = ∂h/∂l, rows (range, bearing).
  const double b00 = dx / r;
  const double b01 = dy / r;
  const double b10 = -b01 / r;
  const double b11 = b00 / r;
  const double y_r = z.range - r;
  const double y_b = wrap(z.bearing - wrap(std::atan2(dy, dx) - pose.theta));
  // G = ΣBᵀ, S = BG + R.
  const double g00 = lm.s00 * b00 + lm.s01 * b01;
  const double g01 = lm.s00 * b10 + lm.s01 * b11;
  const double g10 = lm.s01 * b00 + lm.s11 * b01;
  const double g11 = lm.s01 * b10 + lm.s11 * b11;
  const double s00 = (b00 * g00 + b01 * g10) + r_range_;
  const double s01 = b00 * g01 + b01 * g11;
  const double s11 = (b10 * g01 + b11 * g11) + r_bearing_;
  const double det = s00 * s11 - s01 * s01;
  const double k00 = (g00 * s11 - g01 * s01) / det;
  const double k01 = (g01 * s00 - g00 * s01) / det;
  const double k10 = (g10 * s11 - g11 * s01) / det;
  const double k11 = (g11 * s00 - g10 * s01) / det;
  // Joseph form, which stays positive semidefinite under rounding: A = I − KB.
  const double a00 = 1.0 - (k00 * b00 + k01 * b10);
  const double a01 = -(k00 * b01 + k01 * b11);
  const double a10 = -(k10 * b00 + k11 * b10);
  const double a11 = 1.0 - (k10 * b01 + k11 * b11);
  const double m00 = a00 * lm.s00 + a01 * lm.s01;
  const double m01 = a00 * lm.s01 + a01 * lm.s11;
  const double m10 = a10 * lm.s00 + a11 * lm.s01;
  const double m11 = a10 * lm.s01 + a11 * lm.s11;
  const double rr = r_range_;
  const double rb = r_bearing_;
  const LandmarkGaussian updated{
      lm.x + (k00 * y_r + k01 * y_b),
      lm.y + (k10 * y_r + k11 * y_b),
      (m00 * a00 + m01 * a01) + (rr * (k00 * k00) + rb * (k01 * k01)),
      (m00 * a10 + m01 * a11) + (rr * (k00 * k10) + rb * (k01 * k11)),
      (m10 * a10 + m11 * a11) + (rr * (k10 * k10) + rb * (k11 * k11)),
  };
  const double d2 =
      ((s11 * (y_r * y_r) - 2.0 * (s01 * (y_r * y_b))) + s00 * (y_b * y_b)) / det;
  return {updated, -0.5 * (d2 + std::log(det))};
}

bool FastSlam1::observe(const std::vector<LandmarkObs>& observations) {
  std::vector<double> log_like(particles_.size(), 0.0);
  bool weighted = false;
  for (const LandmarkObs& obs : observations) {  // ascending id
    const Detection z{obs.bearing, obs.range};
    const auto known = std::find(ids_.begin(), ids_.end(), obs.id);
    if (known == ids_.end()) {
      ids_.push_back(obs.id);
      for (size_t i = 0; i < particles_.size(); ++i) {
        maps_[i] = maps_[i].appended(initial(particles_[i], z));
      }
      continue;
    }
    const int slot = static_cast<int>(known - ids_.begin());
    weighted = true;
    for (size_t i = 0; i < particles_.size(); ++i) {
      const auto [leaf, ll] = corrected(particles_[i], maps_[i].get(slot), z);
      maps_[i] = maps_[i].replaced(slot, leaf);
      log_like[i] += ll;
    }
  }
  if (weighted) reweight(log_like);
  return weighted;
}

bool FastSlam1::associate(const std::vector<Detection>& detections) {
  associating_ = true;
  std::vector<double> log_like(particles_.size(), 0.0);
  bool weighted = false;
  for (size_t i = 0; i < particles_.size(); ++i) {
    LandmarkTree tree = maps_[i];
    const int candidates = tree.size();
    weighted = weighted || (candidates > 0 && !detections.empty());
    for (const Detection& z : detections) {
      double best = log_new_;
      int match = -1;
      LandmarkGaussian updated;
      for (int slot = 0; slot < candidates; ++slot) {
        const auto [leaf, ll] = corrected(particles_[i], tree.get(slot), z);
        if (ll > best) {
          best = ll;
          match = slot;
          updated = leaf;
        }
      }
      tree = match < 0 ? tree.appended(initial(particles_[i], z)) : tree.replaced(match, updated);
      log_like[i] += best;
    }
    maps_[i] = tree;
  }
  if (weighted) reweight(log_like);
  return weighted;
}

void FastSlam1::reweight(const std::vector<double>& log_like) {
  // w ← w·exp(ll), normalized. Subtracting the maximum first keeps exp from underflowing
  // for all particles at once.
  const double top = *std::max_element(log_like.begin(), log_like.end());
  std::vector<double> raw(w_.size());
  double total = 0.0;
  for (size_t i = 0; i < w_.size(); ++i) {
    raw[i] = w_[i] * std::exp(log_like[i] - top);
    total += raw[i];
  }
  if (total > 0.0) {  // 0 only if every particle with weight left underflows
    for (size_t i = 0; i < w_.size(); ++i) w_[i] = raw[i] / total;
  }
}

std::optional<std::vector<int>> FastSlam1::resample() {
  double square = 0.0;
  for (const double v : w_) square += v * v;
  if (1.0 / square >= threshold_ * static_cast<double>(m_)) return std::nullopt;
  double u = rng_.uniform01() * inv_m_;
  double c = w_[0];
  int i = 0;
  std::vector<int> ancestors;
  std::vector<Pose> particles;
  std::vector<LandmarkTree> maps;
  ancestors.reserve(w_.size());
  particles.reserve(w_.size());
  maps.reserve(w_.size());
  for (int k = 0; k < m_; ++k) {
    while (i < m_ - 1 && u > c) {
      i += 1;
      c += w_[static_cast<size_t>(i)];
    }
    ancestors.push_back(i);
    particles.push_back(particles_[static_cast<size_t>(i)]);
    maps.push_back(maps_[static_cast<size_t>(i)]);
    u += inv_m_;
  }
  particles_ = std::move(particles);
  maps_ = std::move(maps);
  w_.assign(w_.size(), inv_m_);
  return ancestors;
}

std::pair<Pose, std::array<double, 3>> FastSlam1::pose() const {
  double x = 0.0, y = 0.0, s_sin = 0.0, s_cos = 0.0;
  for (size_t i = 0; i < w_.size(); ++i) {
    const Pose& p = particles_[i];
    x += w_[i] * p.x;
    y += w_[i] * p.y;
    s_sin += w_[i] * slam::core::libm_sin(p.theta);
    s_cos += w_[i] * slam::core::libm_cos(p.theta);
  }
  const double theta = std::atan2(s_sin, s_cos);
  double var_x = 0.0, var_y = 0.0, var_t = 0.0;
  for (size_t i = 0; i < w_.size(); ++i) {
    const double dx = particles_[i].x - x;
    const double dy = particles_[i].y - y;
    const double dt = wrap(particles_[i].theta - theta);
    var_x += w_[i] * (dx * dx);
    var_y += w_[i] * (dy * dy);
    var_t += w_[i] * (dt * dt);
  }
  return {Pose{x, y, theta}, {std::sqrt(var_x), std::sqrt(var_y), std::sqrt(var_t)}};
}

std::vector<LandmarkEstimate> FastSlam1::landmarks() const {
  // Mean and standard deviations of the mixture: the average of the covariances plus the
  // spread of the means. Without ids, the map of the best particle.
  std::vector<LandmarkEstimate> out;
  if (associating_) {
    const auto best = std::max_element(w_.begin(), w_.end()) - w_.begin();  // first maximum
    const LandmarkTree& tree = maps_[static_cast<size_t>(best)];
    for (int slot = 0; slot < tree.size(); ++slot) {
      const LandmarkGaussian& lm = tree.get(slot);
      out.push_back({slot, lm.x, lm.y, true, std::sqrt(lm.s00), std::sqrt(lm.s11)});
    }
    return out;
  }
  for (size_t slot = 0; slot < ids_.size(); ++slot) {
    double x = 0.0, y = 0.0;
    for (size_t i = 0; i < w_.size(); ++i) {
      const LandmarkGaussian& lm = maps_[i].get(static_cast<int>(slot));
      x += w_[i] * lm.x;
      y += w_[i] * lm.y;
    }
    double var_x = 0.0, var_y = 0.0;
    for (size_t i = 0; i < w_.size(); ++i) {
      const LandmarkGaussian& lm = maps_[i].get(static_cast<int>(slot));
      const double dx = lm.x - x;
      const double dy = lm.y - y;
      var_x += w_[i] * (lm.s00 + dx * dx);
      var_y += w_[i] * (lm.s11 + dy * dy);
    }
    out.push_back(LandmarkEstimate{ids_[slot], x, y, true, std::sqrt(var_x), std::sqrt(var_y)});
  }
  return out;
}

void FastSlam1::update(const Step& step, TraceRecorder* recorder) {
  if (step.has_odom) move(step.odom);
  const bool weighted = step.has_detections ? associate(step.detections) : observe(step.obs);
  const std::optional<std::vector<int>> ancestors = weighted ? resample() : std::nullopt;
  const auto [mean, cov] = pose();
  poses_.push_back(mean);
  if (recorder == nullptr) return;
  recorder->pose_estimated(step.t, mean, cov);
  std::vector<Particle> cloud;
  std::vector<std::vector<LandmarkEstimate>> maps;
  cloud.reserve(w_.size());
  maps.reserve(w_.size());
  for (size_t i = 0; i < w_.size(); ++i) {
    cloud.push_back(Particle{particles_[i].x, particles_[i].y, particles_[i].theta, w_[i]});
    std::vector<LandmarkEstimate>& map = maps.emplace_back();
    for (int slot = 0; slot < maps_[i].size(); ++slot) {
      const LandmarkGaussian& lm = maps_[i].get(slot);
      map.push_back(LandmarkEstimate{id_of(slot), lm.x, lm.y});
    }
  }
  recorder->particles_updated(step.t, cloud, ancestors);
  recorder->particle_maps_updated(step.t, maps);
  recorder->landmarks_updated(step.t, landmarks());
}

EstimateResult FastSlam1::finalize(TraceRecorder* /*recorder*/) {
  EstimateResult result;
  result.poses = poses_;
  // Slots are not ground-truth ids, so without ids there is nothing to score by id.
  result.has_landmarks = !associating_;
  if (result.has_landmarks) result.landmarks = landmarks();
  return result;
}

}  // namespace slam::filter_based
