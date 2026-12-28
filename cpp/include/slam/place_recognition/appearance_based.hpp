#pragma once

// Loop closure candidates from images, the page "Appearance-Based Place Recognition". C++
// mirror of python/slam/place_recognition/appearance_based.py, same operation order.
//
// Every new image is scored against the earlier ones by its bag of words. Two checks follow
// (Gálvez-López & Tardós, T-RO 28(5), 2012). Consecutive images must find the same place, and
// the matched features must agree with one relative pose of the camera.
//
// The images are simulated. A robot drives along a square corridor whose walls carry objects,
// and an object is a group of points with binary descriptors. A share of the objects repeats
// in many places. Descriptors are random bit strings around a limited number of prototypes and
// bits flip at every observation. Pixels, visibility and occlusion come from the camera model.

#include <array>
#include <vector>

#include "slam/core/bag_of_words.hpp"
#include "slam/core/rng.hpp"
#include "slam/core/types.hpp"

namespace slam::place_recognition {

// --- the simulated building ---

inline constexpr double kOuter = 8.0;  // half widths of the square corridor, in meters
inline constexpr double kInner = 5.0;
inline constexpr double kCenterLine = 0.5 * (kOuter + kInner);

core::CameraConfig corridor_camera();

// Points on a wall: offset along it, height, and descriptor.
struct WallObject {
  std::vector<std::array<double, 2>> offsets;
  std::vector<core::Descriptor> descriptors;
};

// What all buildings have in common: the prototypes and the repeated objects.
struct Style {
  std::vector<core::Descriptor> prototypes;
  std::vector<WallObject> common;
};

WallObject draw_object(const std::vector<core::Descriptor>& prototypes, core::Rng& rng);
Style draw_style(int n_prototypes, int n_common, core::Rng& rng);

struct Building {
  std::vector<core::Vec3> points;
  std::vector<core::Descriptor> descriptors;
};

// Objects along both walls of the four sides. Each one is drawn from the common objects with
// probability `repeated` and is unique otherwise. With `twin` the third side carries the
// objects of the first, so that two places look exactly alike.
Building build(const Style& style, double repeated, bool twin, core::Rng& rng);

// Position after the distance s along the center line, moved `shift` to the right.
core::Point ring_point(double s, double shift);
core::Pose ring_pose(double s, double shift);

struct View {
  core::Pose pose;
  std::vector<core::Feature> features;

  std::vector<core::Descriptor> descriptors() const;
};

// `count` images, `step` meters apart. From the second lap on the robot keeps `shift` meters
// to the right of its first path.
std::vector<View> drive(const Building& building, const core::CameraConfig& camera, int count,
                        double step, double shift, long long seed);

// The ground truth: close to each other and facing about the same way.
bool same_place(const core::Pose& a, const core::Pose& b, double radius = 4.0,
                double min_cosine = 0.8);

// --- detection ---

// Matches of the two images that agree with one essential matrix, found by RANSAC.
// `threshold` is a distance in pixels. 0 when no relative pose was found.
int geometric_inliers(const std::vector<core::Feature>& a, const std::vector<core::Feature>& b,
                      const core::CameraConfig& camera, core::Rng& rng, double threshold = 2.0,
                      int max_trials = 100);

struct Candidate {
  int image = -1;           // the best earlier image, -1 for none
  double score = 0.0;       // similarity of the bags of words
  double normalized = 0.0;  // divided by the similarity to the previous image
  int streak = 0;           // see `streaks`
};

// For every query the number of consecutive queries, up to this one, whose best images differ
// by at most `near` from one to the next. 0 for a query without an image (-1).
std::vector<int> streaks(const std::vector<int>& images, int near = 3);

// For every image the most similar one among those at least `exclude` >= 1 images older. The
// first image wins a tie.
std::vector<Candidate> candidates(const std::vector<core::BowVector>& vectors, int size,
                                  int exclude = 15, int near = 3);

// --- evaluation ---

struct Operating {
  double threshold = 0.0;
  double precision = 0.0;
  double recall = 0.0;
};

// One point for every different score used as the threshold, from the highest to the lowest.
// `scores` and `correct` belong to the reported loop closures; `positives` is the number of
// images for which a loop closure exists.
std::vector<Operating> precision_recall(const std::vector<double>& scores,
                                        const std::vector<bool>& correct, int positives);
// The largest recall without a single false loop closure.
double recall_at_full_precision(const std::vector<Operating>& curve);

}  // namespace slam::place_recognition
