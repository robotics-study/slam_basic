#pragma once

// The three tasks of ORB-SLAM on given features (Mur-Artal, Montiel & Tardos, T-RO 31(5),
// 2015; the stereo version Mur-Artal & Tardos, T-RO 33(5), 2017), one after another. C++
// mirror of python/slam/visual_slam/orb_slam.py, same operation order.
//
// Tracking predicts the camera with a constant velocity, looks for the points of the local
// map near their predicted pixels and computes the pose. Local mapping adds points, removes
// points that too few keyframes confirm and adjusts the keyframes that share points with the
// newest. Loop closing asks a bag-of-words index for keyframes that look like the newest
// one, checks the candidates by a similarity transform between the two sets of points, and
// distributes the error over the essential graph.

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "slam/core/bag_of_words.hpp"
#include "slam/core/similarity.hpp"
#include "slam/visual_slam/front_end.hpp"

namespace slam::visual_slam {

// Keyframe `newest` seen again from `earlier`. `corrected` is the camera of `newest` in the
// earlier part of the map, with the scale that its own part has there.
struct Loop {
  int earlier = 0;
  int newest = 0;
  core::Similarity3 corrected;
  std::vector<std::pair<int, int>> pairs;  // (point of the newest part, point of the earlier)
};

class OrbSlam final : public VisualEstimator {
 public:
  explicit OrbSlam(core::ParamSet params);
  std::string name() const override { return "orb_slam"; }

  // --- covisibility graph ---

  // (shared points, keyframe) of the keyframes that share at least `least` points with k,
  // the largest number first.
  std::vector<std::pair<int, int>> covisible(int k, int least) const;
  // k and the keyframes that share the most points with it, ascending.
  std::vector<int> neighborhood(int k) const;
  // The neighborhood of k and the neighborhoods of its keyframes (K1 and K2 of the paper),
  // ascending.
  std::vector<int> local_map(int k) const;
  // The spanning tree, the pairs with many shared points and the loops so far.
  std::vector<std::pair<int, int>> essential_graph() const;
  // Earlier keyframes outside the local map that look more like k than the least similar of
  // its neighbors in the covisibility graph, the best first.
  std::vector<int> candidates(int k) const;

  const std::vector<Loop>& loops() const { return loops_; }
  // Of every keyframe in the spanning tree, -1 for the root.
  const std::vector<int>& parents() const { return parents_; }

 protected:
  void begin() override;
  std::optional<Located> track(const std::vector<core::Feature>& features,
                               const core::Pose3& predicted) override;
  void grow(int k, core::TraceRecorder* recorder) override;

 private:
  // For every point the feature with the most similar descriptor among those within the
  // search radius of its predicted pixel. A feature keeps its best point.
  Matches search(const core::Pose3& pose, const std::vector<core::Feature>& features,
                 const std::vector<int>& ids) const;
  // Links every keyframe up to k to the earlier one with the most shared points.
  void join(int k);
  void cull(int k);
  void close(int k, core::TraceRecorder* recorder);
  // The points that keyframe k sees against the points around `earlier`. RANSAC gives a
  // similarity transform, and the earlier points then give the pose of camera k.
  std::optional<Loop> verify(int earlier, int k);
  // Optimizes the keyframes over the essential graph. All edges keep the relative poses of
  // the map except the new loop. The points and the frames follow the keyframe they belong
  // to.
  void correct(const Loop& loop);
  // Makes one point of the two that show the same landmark, first for the pairs that
  // confirmed the loop, then for all points near the newest keyframe.
  void fuse(const Loop& loop);

  double radius_;
  int shared_;
  int strong_;
  int local_;
  bool closing_;
  int candidates_;
  int branching_;
  int depth_;
  int training_;
  bool full_;
  core::Vocabulary vocabulary_;
  core::InvertedIndex index_{0};
  std::vector<core::BowVector> bows_;
  std::vector<Loop> loops_;
  std::vector<int> parents_;
  std::map<int, int> born_;  // keyframe that created a point
};

}  // namespace slam::visual_slam
