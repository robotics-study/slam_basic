#pragma once

// Keyframes and map points of a feature-based visual system, and the steps that build them.
// C++ mirror of python/slam/visual_slam/feature_map.py, same operation order.
//
// A keyframe is a frame whose features are kept. A map point is a position with one binary
// descriptor and the list of the keyframes that see it. The steps are matching by
// descriptor, the camera pose from matched points (P3P inside RANSAC), new points from a
// stereo pair or from two keyframes, and bundle adjustment of some keyframes while the
// others stay fixed. Poses are T_world_camera.

#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "slam/core/params.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::visual_slam {

struct Settings {
  core::CameraConfig camera;
  bool stereo = true;  // false: the column in the right image is not read
  int max_hamming = 0;
  double match_ratio = 0.0;
  double threshold = 0.0;  // largest reprojection error of an inlier (px)
  double confidence = 0.0;
  int max_trials = 0;
  int min_inliers = 0;
  double min_parallax = 0.0;    // between the two rays of a new point (rad)
  double start_parallax = 0.0;  // median over the points of the first two keyframes (rad)
  double min_disparity = 0.0;   // of a new point from one stereo pair (px)
  double huber = 0.0;           // width of the Huber loss (px)
  int max_iterations = 0;

  // From the parameters that all visual estimators declare under the same names.
  static Settings of(const core::ParamSet& params);
};

struct MapPoint {
  core::Vec3 position{};
  core::Descriptor descriptor{};
  std::map<int, int> seen;  // keyframe -> index of its feature
};

struct Keyframe {
  int step = 0;
  core::Pose3 pose;
  std::vector<core::Feature> features;
  std::vector<int> points;  // map point of every feature, -1 for none
};

using Matches = std::vector<std::pair<int, int>>;  // (index of the feature, map point)

// The pose of a frame and its confirmed matches.
struct Located {
  core::Pose3 pose;
  Matches matches;
};

struct Frame {
  int step = 0;
  std::vector<core::Feature> features;
};

// The descriptor of a feature. Throws std::invalid_argument when it has none.
const core::Descriptor& described(const core::Feature& feature);

class FeatureMap {
 public:
  FeatureMap() = default;
  explicit FeatureMap(const Settings& settings) : settings_(settings) {}

  std::vector<Keyframe> keyframes;
  std::map<int, MapPoint> points;  // by id, which is the order of creation

  // --- measurements ---

  // (u, v), or (u, v, u_right) when the stereo camera saw the point twice.
  std::vector<double> pixel(const core::Feature& feature) const;
  // Length of the reprojection error (px), infinite behind the camera.
  double error(const core::Pose3& pose, const core::Vec3& position,
               const core::Feature& feature) const;

  // --- a new frame against the map ---

  // The map points that some of the keyframes see, ascending.
  std::vector<int> points_of(const std::vector<int>& of) const;
  Matches match_points(const std::vector<core::Feature>& features,
                       const std::vector<int>& ids) const;
  Matches confirmed(const core::Pose3& pose, const std::vector<core::Feature>& features,
                    const Matches& matches) const;
  // The camera pose from the points `ids` without a prediction.
  std::optional<Located> locate(const std::vector<core::Feature>& features,
                                const std::vector<int>& ids, core::Rng& rng) const;
  // The camera pose from matches that may be wrong. nullopt when fewer than min_inliers of
  // them agree.
  std::optional<Located> locate_from(const std::vector<core::Feature>& features,
                                     const Matches& matches, core::Rng& rng) const;
  // The pose with the smallest robust reprojection error of the matches that fit it, while
  // the points stay fixed. The set of these matches is determined again after every
  // solution. nullopt when it is too small.
  std::optional<Located> refine(const core::Pose3& start,
                                const std::vector<core::Feature>& features,
                                const Matches& matches) const;

  // --- growth ---

  int add_keyframe(int step, const core::Pose3& pose, const std::vector<core::Feature>& features,
                   const Matches& matches);
  void observe(int k, int f, int p);
  // Looks at the features of keyframe k without a point that resemble one of the points
  // `ids`. The pair is added when it fits. When it does not, a point seen only once is
  // dropped, and otherwise the feature is taken for wrong and left out of the creation of
  // points. Two points with the same descriptor would fail the ratio test in every later
  // frame.
  void associate(int k, const std::vector<int>& ids);
  // A point for every feature that has none yet, from its disparity. Returns how many.
  int add_stereo_points(int k);
  // Points for features of the keyframes a and b that match each other and belong to no map
  // point yet. Returns how many passed the tests of parallax and error.
  int triangulate_pair(int a, int b);
  // A map from several images of one camera. The relative pose of the first and the last
  // one gives points, the frames between them are located against these, and bundle
  // adjustment refines all of them. The images leave the distance between the first and the
  // last center open, and `length` sets it. False, with an empty map, when the parallax is
  // too small.
  bool start_from(const std::vector<Frame>& frames, const core::Pose3& origin, double length,
                  core::Rng& rng);

  // --- bundle adjustment ---

  // Bundle adjustment of the keyframes `free` and of the points they see. Other keyframes
  // that see these points keep their poses, and keyframe 0 always does. With one
  // camera and a single fixed pose the images do not determine the scale, so the result is
  // scaled back to the previous length. Then observations with a large error are removed.
  void adjust(const std::vector<int>& free);
  void remove_outliers(const std::vector<int>& ids);
  // Gives the observations of point p to q and removes p.
  void merge(int p, int q);
  // Merges the points of keyframe k into those of `ids` that they resemble and whose
  // prediction fits the same feature.
  void merge_similar(int k, const std::vector<int>& ids);
  void remove(int p);

 private:
  Keyframe& at(int k) { return keyframes[static_cast<size_t>(k)]; }
  const Keyframe& at(int k) const { return keyframes[static_cast<size_t>(k)]; }
  core::Point ray(const core::Feature& feature) const;
  int create(const core::Vec3& position, const core::Descriptor& descriptor);
  // Features of keyframe k from which a new point may be made.
  std::vector<int> free_features(int k) const;
  // Two views determine a point, and so does one stereo view.
  bool supported(const MapPoint& point) const;

  Settings settings_;
  int next_ = 0;
  // Last keyframe of a map started from one camera, -1 while there is none. Its distance to
  // keyframe 0 is the length that was chosen for the map.
  int reference_ = -1;
  // Features (keyframe, index) that contradict the point they resemble.
  std::set<std::pair<int, int>> rejected_;
};

}  // namespace slam::visual_slam
