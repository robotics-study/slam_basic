#include "slam/core/loops.hpp"

#include <algorithm>
#include <cmath>

#include "slam/core/geometry.hpp"

namespace slam::core {
namespace {

double distance(const Pose& a, const Pose& b) {
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

}  // namespace

LoopClosureSimulator::LoopClosureSimulator(const LoopClosureConfig& config,
                                           const std::vector<Pose>& poses, long long seed)
    : config_(config),
      poses_(poses),
      rng_true_(substream(seed, Stream::LOOP_TRUE)),
      rng_alias_(substream(seed, Stream::LOOP_ALIAS)),
      rng_random_(substream(seed, Stream::LOOP_RANDOM)) {}

void LoopClosureSimulator::observe(Step& step) {
  int n_past = step.t - config_.min_gap + 1;  // candidates are i = 0 .. n_past - 1
  std::vector<Labeled> found;
  add_correct(step.t, n_past, found);
  add_aliased(step.t, n_past, found);
  add_random(step.t, n_past, found);
  // Stable: equal i keeps the kind order.
  std::stable_sort(found.begin(), found.end(),
                   [](const Labeled& a, const Labeled& b) { return a.loop.i < b.loop.i; });
  step.has_loops = true;
  for (const Labeled& f : found) {
    step.loops.push_back(f.loop);
    step.loop_inliers.push_back(f.correct);
  }
}

// Candidate step nearest to the target position (ties: the smallest index).
std::optional<int> LoopClosureSimulator::nearest(const Pose& target,
                                                 const std::vector<int>& candidates) const {
  std::optional<int> best;
  double best_dist = INFINITY;
  for (int i : candidates) {
    double dist = distance(poses_[static_cast<size_t>(i)], target);
    if (dist < best_dist) {
      best = i;
      best_dist = dist;
    }
  }
  return best;
}

// The noisy pose of `target` in the frame of step i.
LoopClosure LoopClosureSimulator::measure(Rng& rng, int i, const Pose& target) const {
  Twist d = pose_minus(poses_[static_cast<size_t>(i)], target);
  double ex = rng.gaussian(0.0, config_.sigma_xy);
  double ey = rng.gaussian(0.0, config_.sigma_xy);
  double etheta = rng.gaussian(0.0, config_.sigma_theta);
  return LoopClosure{i, Twist{d.dx + ex, d.dy + ey, wrap(d.dtheta + etheta)}};
}

void LoopClosureSimulator::add_correct(int j, int n_past, std::vector<Labeled>& found) {
  const Pose& here = poses_[static_cast<size_t>(j)];
  std::vector<int> past;
  for (int i = 0; i < n_past; ++i) past.push_back(i);
  std::optional<int> i = nearest(here, past);
  if (!i.has_value() || distance(poses_[static_cast<size_t>(*i)], here) > config_.radius) return;
  if (!rng_true_.bernoulli(config_.p_detect)) return;
  found.push_back({measure(rng_true_, *i, here), true});
}

void LoopClosureSimulator::add_aliased(int j, int n_past, std::vector<Labeled>& found) {
  for (const PlaceAlias& alias : config_.aliases) {
    add_mistake(alias, alias.a, alias.b, j, n_past, found);
    add_mistake(alias, alias.b, alias.a, j, n_past, found);
  }
}

// The robot stands near `twin` and takes it for `origin`.
void LoopClosureSimulator::add_mistake(const PlaceAlias& alias, const Pose& origin,
                                       const Pose& twin, int j, int n_past,
                                       std::vector<Labeled>& found) {
  const Pose& here = poses_[static_cast<size_t>(j)];
  if (distance(here, twin) > alias.radius) return;
  Pose apparent = pose_compose(origin, pose_minus(twin, here));
  std::vector<int> near_origin;
  for (int i = 0; i < n_past; ++i) {
    if (distance(poses_[static_cast<size_t>(i)], origin) <= alias.radius) near_origin.push_back(i);
  }
  std::optional<int> i = nearest(apparent, near_origin);
  if (!i.has_value() || !rng_alias_.bernoulli(alias.p)) return;
  found.push_back({measure(rng_alias_, *i, apparent), false});
}

void LoopClosureSimulator::add_random(int j, int n_past, std::vector<Labeled>& found) {
  const Pose& here = poses_[static_cast<size_t>(j)];
  std::vector<int> elsewhere;
  for (int i = 0; i < n_past; ++i) {
    if (distance(poses_[static_cast<size_t>(i)], here) > config_.radius) elsewhere.push_back(i);
  }
  if (elsewhere.empty() || !rng_random_.bernoulli(config_.p_false)) return;
  int i = elsewhere[static_cast<size_t>(rng_random_.below(static_cast<int>(elsewhere.size())))];
  double dx = config_.radius * (2.0 * rng_random_.uniform01() - 1.0);
  double dy = config_.radius * (2.0 * rng_random_.uniform01() - 1.0);
  double dtheta = rng_random_.gaussian(0.0, config_.sigma_theta);
  found.push_back({LoopClosure{i, Twist{dx, dy, dtheta}}, false});
}

}  // namespace slam::core
