#include "slam/visual_slam/orb_slam.hpp"

#include <algorithm>
#include <numeric>
#include <set>

#include "slam/core/geometry.hpp"
#include "slam/core/least_squares.hpp"
#include "slam/core/matching.hpp"
#include "slam/core/points.hpp"
#include "slam/core/ransac.hpp"
#include "slam/core/reprojection.hpp"
#include "slam/core/se3.hpp"

namespace slam::visual_slam {

using namespace core;

namespace {

// Keyframes that a new point has to be seen from, and the number of later keyframes after
// which this is checked (the values of the paper).
constexpr size_t kMinViews = 3;
constexpr int kTrialKeyframes = 2;
// Point pairs that determine a similarity transform.
constexpr int kSample = 3;

size_t ix(int i) { return static_cast<size_t>(i); }

// The s that minimizes the sum of |target - s source|^2.
double ratio(const std::vector<Vec3>& target, const std::vector<Vec3>& source) {
  double above = 0.0, below = 0.0;
  for (size_t i = 0; i < target.size(); ++i) {
    const Vec3 &a = target[i], &b = source[i];
    above += a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    below += b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
  }
  return above / below;
}

}  // namespace

OrbSlam::OrbSlam(ParamSet params)
    : VisualEstimator(std::move(params)),
      radius_(params_.get_float("search_radius")),
      shared_(params_.get_int("covisibility_min")),
      strong_(params_.get_int("essential_min")),
      local_(params_.get_int("local_keyframes")),
      closing_(params_.get_bool("loop_closing")),
      candidates_(params_.get_int("loop_candidates")),
      branching_(params_.get_int("vocabulary_branching")),
      depth_(params_.get_int("vocabulary_depth")),
      training_(params_.get_int("vocabulary_descriptors")),
      full_(params_.get_bool("full_adjustment")) {}

void OrbSlam::begin() {
  VisualEstimator::begin();
  loops_.clear();
  parents_.clear();
  born_.clear();
  bows_.clear();
  if (!closing_) return;
  // The descriptors of the simulator are random bits, and so are these. The seed is not the
  // one of the scenario: a vocabulary is trained before the images are seen.
  Rng rng(params_.get_int("vocabulary_seed"));
  std::vector<Descriptor> drawn;
  for (int i = 0; i < training_; ++i) drawn.push_back(draw_descriptor(rng));
  vocabulary_ = train_vocabulary(drawn, branching_, depth_, rng);
  index_ = InvertedIndex(vocabulary_.size);
}

// --- covisibility graph ---

std::vector<std::pair<int, int>> OrbSlam::covisible(int k, int least) const {
  std::map<int, int> counts;
  for (const int p : map_.keyframes[ix(k)].points) {
    if (p < 0) continue;
    for (const auto& [other, f] : map_.points.at(p).seen) {
      if (other != k) ++counts[other];
    }
  }
  std::vector<std::pair<int, int>> found;
  for (const auto& [i, n] : counts) {
    if (n >= least) found.emplace_back(n, i);
  }
  std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) {
    return a.first != b.first ? a.first > b.first : a.second < b.second;
  });
  return found;
}

std::vector<int> OrbSlam::neighborhood(int k) const {
  std::vector<int> out{k};
  for (const auto& [n, i] : covisible(k, shared_)) {
    if (static_cast<int>(out.size()) > local_) break;
    out.push_back(i);
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::vector<int> OrbSlam::local_map(int k) const {
  std::set<int> out;
  for (const int i : neighborhood(k)) {
    for (const int j : neighborhood(i)) out.insert(j);
  }
  return {out.begin(), out.end()};
}

// --- tracking ---

std::optional<Located> OrbSlam::track(const std::vector<Feature>& features,
                                      const Pose3& predicted) {
  const std::vector<int> ids = map_.points_of(local_map(newest()));
  // The paper refines the predicted pose with all matches at once. With some thirty matches
  // a few wrong ones pull that solution away, so RANSAC removes them first.
  const auto found = map_.locate_from(features, search(predicted, features, ids), rng_);
  return found ? found : map_.locate(features, ids, rng_);
}

Matches OrbSlam::search(const Pose3& pose, const std::vector<Feature>& features,
                        const std::vector<int>& ids) const {
  std::map<int, std::pair<int, int>> best;  // feature -> (distance, point)
  for (const int p : ids) {
    const MapPoint& point = map_.points.at(p);
    const Vec3 x = act_inverse(pose, point.position);
    if (!(x[2] > 0.0)) continue;
    const Vector at = predict_pixel(settings_.camera, x, false);
    std::vector<int> near;
    std::vector<Descriptor> there;
    for (size_t f = 0; f < features.size(); ++f) {
      const double du = features[f].u - at[0], dv = features[f].v - at[1];
      if (du * du + dv * dv <= radius_ * radius_) {
        near.push_back(static_cast<int>(f));
        there.push_back(described(features[f]));
      }
    }
    for (const Match& m : nearest({point.descriptor}, there)) {
      const int f = near[ix(m.train)];
      if (m.distance > settings_.max_hamming ||
          !(static_cast<double>(m.distance) <
            settings_.match_ratio * static_cast<double>(m.second))) {
        continue;
      }
      const auto it = best.find(f);
      if (it == best.end() || m.distance < it->second.first) best[f] = {m.distance, p};
    }
  }
  Matches out;
  for (const auto& [f, found] : best) out.emplace_back(f, found.second);
  return out;
}

// --- local mapping ---

void OrbSlam::grow(int k, TraceRecorder* recorder) {
  join(k);
  const auto others = [k](std::vector<int> of) {
    of.erase(std::remove(of.begin(), of.end(), k), of.end());
    return of;
  };
  const std::vector<int> near = others(neighborhood(k));
  map_.associate(k, map_.points_of(others(local_map(k))));
  if (settings_.stereo) map_.add_stereo_points(k);
  for (const int other : near) map_.triangulate_pair(other, k);
  for (const auto& [p, point] : map_.points) born_.emplace(p, k);
  cull(k);
  map_.adjust(neighborhood(k));
  if (closing_) close(k, recorder);
}

void OrbSlam::join(int k) {
  for (int i = static_cast<int>(parents_.size()); i <= k; ++i) {
    int parent = i - 1;
    for (const auto& [n, j] : covisible(i, 1)) {
      if (j < i) {
        parent = j;
        break;
      }
    }
    parents_.push_back(parent);
  }
}

void OrbSlam::cull(int k) {
  for (auto it = born_.begin(); it != born_.end();) {
    if (it->second + kTrialKeyframes > k) {
      ++it;
      continue;
    }
    const auto point = map_.points.find(it->first);
    if (point != map_.points.end() && point->second.seen.size() < kMinViews) {
      map_.remove(it->first);
    }
    it = born_.erase(it);
  }
}

// --- loop closing ---

void OrbSlam::close(int k, TraceRecorder* recorder) {
  for (int i = static_cast<int>(bows_.size()); i <= k; ++i) {
    std::vector<Descriptor> seen;
    for (const Feature& f : map_.keyframes[ix(i)].features) seen.push_back(described(f));
    // Random training descriptors say nothing about how frequent a word is.
    bows_.push_back(
        bow_vector(vocabulary_.words(seen), std::vector<double>(ix(vocabulary_.size), 1.0)));
    index_.add(bows_.back());
  }
  for (const int earlier : candidates(k)) {
    const std::optional<Loop> loop = verify(earlier, k);
    if (!loop) continue;
    loops_.push_back(*loop);
    if (recorder != nullptr) {
      const Keyframe &a = map_.keyframes[ix(earlier)], &b = map_.keyframes[ix(k)];
      recorder->constraint_added(a.step, b.step,
                                 pose_minus(body(a.pose), body(rigid(loop->corrected))), true);
    }
    correct(*loop);
    fuse(*loop);
    if (full_) {
      std::vector<int> all(map_.keyframes.size());
      std::iota(all.begin(), all.end(), 0);
      map_.adjust(all);
    }
    return;
  }
}

std::vector<int> OrbSlam::candidates(int k) const {
  const std::vector<int> around = local_map(k);
  std::set<int> linked(around.begin(), around.end());
  for (const auto& [n, i] : covisible(k, 1)) linked.insert(i);
  const auto near = covisible(k, shared_);
  if (near.empty()) return {};
  double least = similarity(bows_[ix(k)], bows_[ix(near.front().second)]);
  for (const auto& [n, i] : near) {
    least = std::min(least, similarity(bows_[ix(k)], bows_[ix(i)]));
  }
  const std::vector<double> scores = index_.scores(bows_[ix(k)]);
  std::vector<int> found;
  for (int i = 0; i < k; ++i) {
    if (linked.count(i) == 0 && scores[ix(i)] > 0.0 && scores[ix(i)] >= least) found.push_back(i);
  }
  std::stable_sort(found.begin(), found.end(),
                   [&](int a, int b) { return scores[ix(a)] > scores[ix(b)]; });
  if (static_cast<int>(found.size()) > candidates_) found.resize(ix(candidates_));
  return found;
}

std::optional<Loop> OrbSlam::verify(int earlier, int k) {
  const Keyframe& frame = map_.keyframes[ix(k)];
  Matches mine;
  std::vector<Feature> features;
  for (size_t f = 0; f < frame.points.size(); ++f) {
    if (frame.points[f] < 0) continue;
    mine.emplace_back(static_cast<int>(f), frame.points[f]);
    features.push_back(frame.features[f]);
  }
  struct Pair {
    int feature, own, other;
  };
  std::vector<Pair> pairs;
  std::vector<Vec3> source, target;
  for (const auto& [i, q] : map_.match_points(features, map_.points_of(neighborhood(earlier)))) {
    pairs.push_back({mine[ix(i)].first, mine[ix(i)].second, q});
    source.push_back(act_inverse(frame.pose, map_.points.at(mine[ix(i)].second).position));
    target.push_back(map_.points.at(q).position);
  }
  // The larger error of both directions: the earlier point in keyframe k, and the point of
  // k in the first keyframe that saw the earlier one.
  const auto error = [&](const Similarity3& a, int i) {
    const Pair& pair = pairs[ix(i)];
    const auto& [j, g] = *map_.points.at(pair.other).seen.begin();
    const Keyframe& other = map_.keyframes[ix(j)];
    return std::max(
        map_.error(rigid(a), target[ix(i)], frame.features[ix(pair.feature)]),
        map_.error(other.pose, act(a, source[ix(i)]), other.features[ix(g)]));
  };
  const auto fit = [&](const std::vector<int>& sample) {
    std::vector<Vec3> from, to;
    for (const int i : sample) {
      from.push_back(source[ix(i)]);
      to.push_back(target[ix(i)]);
    }
    return std::vector<Similarity3>{align_points(from, to, !settings_.stereo)};
  };
  const auto found =
      ransac<Similarity3>(static_cast<int>(pairs.size()), kSample, fit, error,
                         2.0 * settings_.threshold, rng_, settings_.confidence,
                         settings_.max_trials);
  if (!found || static_cast<int>(found->inliers.size()) < settings_.min_inliers) {
    return std::nullopt;
  }
  Matches agreed;
  for (const int i : found->inliers) agreed.emplace_back(pairs[ix(i)].feature, pairs[ix(i)].other);
  const auto located = map_.refine(rigid(found->model), frame.features, agreed);
  if (!located) return std::nullopt;
  std::set<int> kept;
  for (const auto& [f, p] : located->matches) kept.insert(f);
  Loop loop{earlier, k, {1.0, located->pose.r, located->pose.t}, {}};
  std::vector<Vec3> there, here;
  for (const int i : found->inliers) {
    if (kept.count(pairs[ix(i)].feature) == 0) continue;
    loop.pairs.emplace_back(pairs[ix(i)].own, pairs[ix(i)].other);
    there.push_back(act_inverse(located->pose, target[ix(i)]));
    here.push_back(source[ix(i)]);
  }
  if (!settings_.stereo) loop.corrected.s = ratio(there, here);
  return loop;
}

std::vector<std::pair<int, int>> OrbSlam::essential_graph() const {
  std::set<std::pair<int, int>> edges;
  for (size_t i = 0; i < parents_.size(); ++i) {
    if (parents_[i] >= 0) edges.insert({parents_[i], static_cast<int>(i)});
  }
  for (int i = 0; i <= newest(); ++i) {
    for (const auto& [n, j] : covisible(i, strong_)) {
      if (j < i) edges.insert({j, i});
    }
  }
  for (const Loop& loop : loops_) edges.insert({loop.earlier, loop.newest});
  return {edges.begin(), edges.end()};
}

void OrbSlam::correct(const Loop& loop) {
  const bool with_scale = !settings_.stereo;
  std::vector<Similarity3> old;
  for (const Keyframe& frame : map_.keyframes) old.push_back(from_pose(frame.pose));
  std::vector<Similarity3> start = old;
  const Similarity3 shift = compose(loop.corrected, inverse(old[ix(loop.newest)]));
  for (const int i : neighborhood(loop.newest)) {
    // Keyframe 0 defines the world frame.
    if (i > 0) start[ix(i)] = compose(shift, old[ix(i)]);
  }
  const int dof = with_scale ? kSimilarityDof : kSimilarityDof - 1;
  Matrix weight = zeros(dof, dof);
  for (size_t r = 0; r < ix(dof); ++r) weight[r][r] = 1.0;
  std::vector<Residual> residuals;
  for (const auto& [i, j] : essential_graph()) {
    const bool closes = i == loop.earlier && j == loop.newest;
    residuals.push_back(relative_similarity_residual(
        i, j, compose(inverse(old[ix(i)]), closes ? loop.corrected : old[ix(j)]), weight,
        with_scale));
  }
  std::vector<Variable> variables;
  for (size_t i = 0; i < start.size(); ++i) {
    variables.push_back(similarity_variable(start[i], i == 0, with_scale));
  }
  Options options;
  options.max_iterations = settings_.max_iterations;
  options.step_tolerance = 1e-6;
  std::vector<Similarity3> now;
  for (const Vector& v : optimize(variables, residuals, options).state) {
    now.push_back(to_similarity(v));
  }
  for (auto& [id, point] : map_.points) {
    const size_t i = ix(point.seen.begin()->first);
    point.position = act(now[i], act(inverse(old[i]), point.position));
  }
  for (size_t i = 0; i < now.size(); ++i) map_.keyframes[i].pose = rigid(now[i]);
  for (auto& [i, relative] : frames_) {
    if (i < 0) continue;
    const double k = now[ix(i)].s;
    for (double& x : relative.t) x = k * x;
  }
}

void OrbSlam::fuse(const Loop& loop) {
  const std::vector<int> ids = map_.points_of(neighborhood(loop.earlier));
  for (const auto& [p, q] : loop.pairs) map_.merge(p, q);
  for (const int i : neighborhood(loop.newest)) {
    std::vector<int> present;
    for (const int q : ids) {
      if (map_.points.count(q) > 0) present.push_back(q);
    }
    map_.merge_similar(i, present);
  }
}

}  // namespace slam::visual_slam
